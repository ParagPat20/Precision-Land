"""
FPV-style flight data on the live video (and so on the recordings, which copy the stream).

- Middle: level line with pitch marks, speed on the left, height and climb on the right.
- Top right: arrow to home (nose = up), distance and heading.
- Above the strip: warnings from the flight controller (red) and mission steps (white).
- Bottom strip, where the drone's own frame blocks the view anyway: battery, mAh used, armed time,
  waypoint, learned hover throttle, vibration, satellites and lean, plus 60 s graphs of height,
  throttle and current.

Colour tells what a number belongs to, in the boxes and in the graphs alike:
blue = height, amber = battery, green = throttle, pink = navigation, white = the rest.

The Pi runs hot in flight, so the work per frame is kept small: text is redrawn only when it
changes, graphs GRAPH_HZ times a second, and the finished panels are laid over each frame with
one subtract (light shade + dark text outline) and one OR (the coloured text).
"""
import math
import time
from collections import deque

import cv2
import numpy as np
from pymavlink import mavutil

REDRAW_HZ = 4.0
STALE_AFTER_S = 3.0       # older telemetry shows as "--", never as a frozen number
GRAPH_SPAN_S = 60.0
BASE_W = 1280             # layout is drawn for this width and scaled to the camera width
BASE_H = 118
GRAPH_HZ = 1.0
GRAPH_STEP_S = 0.5        # one graph point per this time (the numbers still follow every redraw)
SHADE = 55                # how much darker the picture gets behind a panel (0 = clear, of 255)

# BGR
WHITE, GREY = (255, 255, 255), (225, 225, 225)
BLUE, AMBER, GREEN, PINK = (255, 205, 60), (40, 185, 255), (110, 245, 90), (235, 140, 255)
RED, YELLOW = (60, 60, 255), (60, 240, 255)
FONT = cv2.FONT_HERSHEY_SIMPLEX
VIBE_HIGH, VIBE_BAD = 30.0, 60.0      # m/s2, the usual ArduPilot limits
MISSION_MODES = ("AUTO",)
MESSAGE_S = 5.0
SHOWN_INFO = ("Mission:", "PrecLand:", "Reached")   # flight steps worth showing; other info is noise
HOVER_PARAM = "MOT_THST_HOVER"    # the flight controller keeps learning it in the air
HOVER_ASK_S = 5.0
PX_PER_DEG = 7.0                  # level line movement per degree of pitch, at BASE_W


def _fmt(value, spec, unit=""):
    return "--" if value is None else f"{format(value, spec)}{unit}"


def _text(raw):
    if isinstance(raw, bytes):
        raw = raw.decode("ascii", "replace")
    return str(raw).split("\0")[0].strip()


def _offset_m(a, b):
    """(north, east) metres from a to b."""
    north = math.radians(b[0] - a[0]) * 6371000.0
    east = math.radians(b[1] - a[1]) * math.cos(math.radians(a[0])) * 6371000.0
    return north, east


class Panel:
    """A piece of overlay: `ink` is the coloured drawing, `dark` is what to take off the picture
    first (SHADE everywhere, everything under the ink and its outline)."""

    def __init__(self, x, y, w, h, k, shade=SHADE):
        self.x, self.y, self.k, self.shade = x, y, k, shade
        self.ink = np.zeros((h, w, 3), np.uint8)
        self.dark = np.full((h, w, 3), shade, np.uint8)
        self._shown = {}

    def changed(self, area, what):
        """True (and the area wiped) when `what` is not what the area (x, y, w, h) shows already."""
        if self._shown.get(area) == what:
            return False
        self._shown[area] = what
        x, y, w, h = (int(v * self.k) for v in area)
        self.ink[y:y + h, x:x + w] = 0
        self.dark[y:y + h, x:x + w] = self.shade
        return True

    def text(self, text, x, y, size, colour, bold=True):
        at, size, t = (int(x * self.k), int(y * self.k)), size * self.k, 2 if bold else 1
        cv2.putText(self.dark, text, at, FONT, size, WHITE, t + 2)
        cv2.putText(self.ink, text, at, FONT, size, colour, t, cv2.LINE_AA)

    def lines(self, lines, colour, thickness=2):
        cv2.polylines(self.dark, lines, False, WHITE, thickness + 2)
        cv2.polylines(self.ink, lines, False, colour, thickness, cv2.LINE_AA)

    def value(self, area, text, size, colour, right=False):
        """Text in its own area, drawn only when it changed."""
        if self.changed(area, (text, colour)):
            x, y, w, h = area
            if right:
                x += w - 4 - cv2.getTextSize(text, FONT, size * self.k, 2)[0][0] / self.k
            self.text(text, x + 3, y + h - 8, size, colour)

    def lay_on(self, frame):
        h, w = self.ink.shape[:2]
        part = frame[self.y:self.y + h, self.x:self.x + w]
        cv2.subtract(part, self.dark, dst=part)
        cv2.bitwise_or(part, self.ink, dst=part)


class FlightHud:
    def __init__(self, vehicle, clock=time.monotonic):
        self.vehicle = vehicle
        self._clock = clock
        self._values = {}            # name -> (time received, value)
        self._was_armed = None       # None until the first look, so an arming we missed is not invented
        self._armed_at = None
        self._flight_s = None        # frozen after disarm until the next arming
        self._home = None
        self._used_at_arm = None
        self._used = None
        self._history = deque()      # (time, height, throttle, current)
        self._message = None         # (time, text, is a warning)
        self._next_hover_ask = 0.0
        self._level = None           # smoothed (roll, pitch) for the level line
        self._panels = {}
        self._message_panel = None   # (text, panel)
        self._size = None
        self._next_graph = 0.0
        self._next_redraw = 0.0
        for name in ("VFR_HUD", "SYS_STATUS", "BATTERY_STATUS", "GLOBAL_POSITION_INT",
                     "ATTITUDE", "MISSION_CURRENT", "GPS_RAW_INT", "VIBRATION", "PARAM_VALUE",
                     "STATUSTEXT"):
            vehicle.add_message_listener(name, self._on_message)

    # ---- telemetry (runs in the MAVLink reader thread: only stores values) ----
    def _put(self, name, value):
        self._values[name] = (self._clock(), value)

    def _get(self, name, stale_after=STALE_AFTER_S):
        entry = self._values.get(name)
        if entry is None or self._clock() - entry[0] > stale_after:
            return None
        return entry[1]

    def _on_message(self, _vehicle, name, msg):
        if name == "VFR_HUD":
            self._put("speed", float(msg.groundspeed))
            self._put("climb", float(msg.climb))
            self._put("throttle", float(msg.throttle))
        elif name == "SYS_STATUS":
            if 0 < msg.voltage_battery < 65535:
                self._put("volts", msg.voltage_battery / 1000.0)
            if msg.current_battery >= 0:
                self._put("amps", msg.current_battery / 100.0)
        elif name == "BATTERY_STATUS":
            if getattr(msg, "id", 0) == 0 and msg.current_consumed >= 0:
                self._put("mah", float(msg.current_consumed))
        elif name == "GLOBAL_POSITION_INT":
            self._put("height", msg.relative_alt / 1000.0)
            if msg.lat or msg.lon:
                self._put("position", (msg.lat / 1e7, msg.lon / 1e7))
            if msg.hdg != 65535:
                self._put("heading", msg.hdg / 100.0)
        elif name == "ATTITUDE":
            self._put("attitude", (msg.roll, msg.pitch))
            tilt = math.cos(msg.roll) * math.cos(msg.pitch)
            self._put("lean", math.degrees(math.acos(max(-1.0, min(1.0, tilt)))))
        elif name == "MISSION_CURRENT":
            self._put("waypoint", int(msg.seq))
            total = int(getattr(msg, "total", 0) or 0)      # 0 = older firmware, 65535 = no mission
            self._put("waypoints", total if 0 < total < 65535 else None)
        elif name == "GPS_RAW_INT":
            if msg.satellites_visible != 255:
                self._put("sats", int(msg.satellites_visible))
        elif name == "VIBRATION":
            self._put("vibe", max(msg.vibration_x, msg.vibration_y, msg.vibration_z))
        elif name == "PARAM_VALUE":
            if _text(msg.param_id) == HOVER_PARAM:
                self._put("hover", float(msg.param_value) * 100.0)
        elif name == "STATUSTEXT":
            text, warning = _text(msg.text), msg.severity <= mavutil.mavlink.MAV_SEVERITY_WARNING
            if warning or text.startswith(SHOWN_INFO):
                # A mission step must not push a fresh warning off the screen.
                old = self._message
                if warning or not (old and old[2] and self._clock() - old[0] < MESSAGE_S):
                    self._message = (self._clock(), text, warning)

    # ---- flight state ----
    def _update(self, now):
        armed = bool(getattr(self.vehicle, "armed", False))
        if armed and self._was_armed is False:
            self._armed_at, self._home = now, None
            self._used_at_arm, self._used = None, None
            self._history.clear()
        if not armed:
            self._armed_at = None
        self._was_armed = armed

        if self._armed_at is not None:
            self._flight_s = now - self._armed_at
            # First values after arming are the start point and the zero of the battery counter.
            if self._home is None and self._flight_s < 5.0:
                self._home = self._get("position")
            mah = self._get("mah")
            if mah is not None:
                if self._used_at_arm is None and self._flight_s < 5.0:
                    self._used_at_arm = mah
                if self._used_at_arm is not None:
                    self._used = max(0.0, mah - self._used_at_arm)

        if armed and now >= self._next_hover_ask:
            self._next_hover_ask = now + HOVER_ASK_S
            self._ask_hover()

        if not self._history or now - self._history[-1][0] >= GRAPH_STEP_S - 0.01:
            self._history.append((now, self._get("height"), self._get("throttle"), self._get("amps")))
        while self._history and now - self._history[0][0] > GRAPH_SPAN_S:
            self._history.popleft()

    def _ask_hover(self):
        """One small request; the answer comes back through the normal reader thread."""
        v = self.vehicle
        try:
            v.send_mavlink(v.message_factory.param_request_read_encode(
                v.target_system, v.target_component, HOVER_PARAM.encode("ascii"), -1))
        except Exception:
            pass        # only a display value: try again next time

    def home_vector(self):
        """(distance in m, direction in degrees from the nose, clockwise) or (None, None)."""
        here, heading = self._get("position"), self._get("heading")
        if not self._home or not here:
            return None, None
        north, east = _offset_m(here, self._home)
        away = math.hypot(north, east)
        if heading is None or away < 2.0:       # too close for a meaningful direction
            return away, None
        return away, (math.degrees(math.atan2(east, north)) - heading) % 360.0

    def values(self):
        """(label, text, colour) for the eight number boxes, row by row."""
        mode = getattr(getattr(self.vehicle, "mode", None), "name", "")
        waypoint = "--"
        if mode in MISSION_MODES:
            total = self._get("waypoints")
            waypoint = _fmt(self._get("waypoint"), "d") + (f"/{total}" if total else "")
        clock = "--" if self._flight_s is None else f"{int(self._flight_s) // 60}:{int(self._flight_s) % 60:02d}"
        vibe = self._get("vibe")
        vibe_colour = WHITE if vibe is None or vibe < VIBE_HIGH else YELLOW if vibe < VIBE_BAD else RED
        return [
            ("BATTERY", _fmt(self._get("volts"), ".1f", " V"), AMBER),
            ("HOVER THR", _fmt(self._get("hover", 3 * HOVER_ASK_S), ".0f", " %"), GREEN),
            ("WAYPOINT", waypoint, PINK),
            ("ARMED TIME", clock, WHITE),
            ("USED", _fmt(self._used, ".0f", " mAh"), AMBER),
            ("VIBRATION", _fmt(vibe, ".0f", " m/s2"), vibe_colour),
            ("SATS", _fmt(self._get("sats"), "d"), PINK),
            ("LEAN", _fmt(self._get("lean"), ".0f", " deg"), WHITE),
        ]

    # ---- drawing ----
    def _build(self, width, height, k):
        """Panels with everything that never changes: the labels."""
        px = lambda v: int(v * k)
        side_y = int(height * 0.47) - px(35)
        strip = Panel(0, height - px(BASE_H), width, px(BASE_H), k)
        for i, (label, _, _) in enumerate(self.values()):
            strip.text(label, 20 + (i % 4) * 155, (i // 4) * 54 + 19, 0.48, WHITE, bold=False)
        for x, title in ((655, "HEIGHT"), (865, "THROTTLE"), (1075, "CURRENT")):
            strip.text(title, x, 21, 0.48, WHITE, bold=False)
        speed = Panel(width // 2 - px(360), side_y, px(130), px(70), k)
        speed.text("SPEED", 8, 16, 0.48, WHITE, bold=False)
        speed.text("m/s", 8, 62, 0.48, WHITE, bold=False)
        alt = Panel(width // 2 + px(230), side_y, px(130), px(70), k)
        alt.text("HEIGHT m", 8, 16, 0.48, WHITE, bold=False)
        home = Panel(width - px(200), px(92), px(190), px(120), k)
        home.text("HOME", 97, 22, 0.48, WHITE, bold=False)
        home.text("HEADING", 97, 74, 0.48, WHITE, bold=False)
        self._panels = {"strip": strip, "speed": speed, "alt": alt, "home": home}
        self._next_graph = 0.0

    def _graph(self, x, w, column, colour, least_span, now):
        panel, k = self._panels["strip"], self._panels["strip"].k
        area = (x - 3, 30, w + 6, BASE_H - 30)
        panel.changed(area, now)
        seen = [row[column] for row in self._history if row[column] is not None]
        if not seen:
            return
        top, bottom = 36.0, BASE_H - 9.0
        low = min(0.0, min(seen))
        scale = (bottom - top) / (max(low + least_span, max(seen)) - low)
        runs = [[]]
        for row in self._history:
            if row[column] is None:          # no data: leave a gap, do not join across it
                runs.append([])
                continue
            runs[-1].append(((x + w - (now - row[0]) / GRAPH_SPAN_S * w) * k,
                             (bottom - (row[column] - low) * scale) * k))
        lines = [np.array(run, np.int32) for run in runs if len(run) > 1]
        if lines:
            panel.lines(lines, colour)

    def _redraw(self, now):
        strip, home = self._panels["strip"], self._panels["home"]
        for i, (_, text, colour) in enumerate(self.values()):
            strip.value((17 + (i % 4) * 155, (i // 4) * 54 + 25, 153, 30), text, 0.74, colour)
        height, throttle, amps = self._get("height"), self._get("throttle"), self._get("amps")
        strip.value((750, 1, 92, 29), _fmt(height, ".1f", " m"), 0.62, BLUE, right=True)
        strip.value((965, 1, 87, 29), _fmt(throttle, ".0f", " %"), 0.62, GREEN, right=True)
        strip.value((1170, 1, 92, 29), _fmt(amps, ".0f", " A"), 0.62, AMBER, right=True)
        if now >= self._next_graph:
            self._next_graph = now + 1.0 / GRAPH_HZ
            self._graph(655, 185, 1, BLUE, 5.0, now)
            self._graph(865, 185, 2, GREEN, 60.0, now)
            self._graph(1075, 185, 3, AMBER, 60.0, now)

        self._panels["speed"].value((5, 20, 122, 30), _fmt(self._get("speed"), ".1f"), 0.85, WHITE)
        self._panels["alt"].value((5, 20, 122, 30), _fmt(height, ".1f"), 0.85, BLUE)
        self._panels["alt"].value((5, 50, 122, 20), f"{_fmt(self._get('climb'), '+.1f')} m/s", 0.45, BLUE)

        away, direction = self.home_vector()
        heading = self._get("heading")
        home.value((94, 25, 95, 29), _fmt(away, ".0f", " m"), 0.65, PINK)
        home.value((94, 77, 95, 29), "--" if heading is None else f"{int(round(heading)) % 360:03d}", 0.65, WHITE)
        step = None if direction is None else int(round(direction / 3.0)) * 3    # finer is not visible
        if home.changed((4, 10, 88, 100), step):
            k, a = home.k, np.linspace(0, 2 * math.pi, 41)
            ring = np.stack([48 + 36 * np.sin(a), 60 - 36 * np.cos(a)], axis=1)
            home.lines([np.int32(ring * k)], GREY, 1)
            home.lines([np.int32(np.array([[48, 18], [48, 30]]) * k)], WHITE)     # the nose
            if step is not None:
                c, n = math.cos(math.radians(step)), math.sin(math.radians(step))
                shape = np.array([[0, 24], [0, -28], [-12, -12], [0, -28], [12, -12]], float)
                turned = shape @ np.array([[c, n], [-n, c]]) + (48, 60)
                home.lines([np.int32(turned * k)], PINK, max(2, int(3 * k)))

    def _message_now(self, width, height, k, now):
        """Panel with the latest message, or None. Warnings get a red plate, so they stand out."""
        if self._message is None or now - self._message[0] > MESSAGE_S:
            return None
        _, text, warning = self._message
        if self._message_panel is None or self._message_panel[0] != (text, warning):
            w = min(width, cv2.getTextSize(text, FONT, 0.7 * k, 2)[0][0] + int(24 * k))
            panel = Panel((width - w) // 2, height - int((BASE_H + 46) * k), w, int(34 * k), k)
            if warning:
                panel.dark[:] = 255
                panel.ink[:] = (40, 40, 200)
            panel.text(text, 12, 24, 0.7, WHITE)
            self._message_panel = ((text, warning), panel)
        return self._message_panel[1]

    def _draw_level_line(self, frame, k):
        now_level = self._get("attitude")
        if now_level is None:
            self._level = None
            return
        # Telemetry comes at 4 Hz: glide towards it so the line does not jump.
        if self._level is None:
            self._level = now_level
        else:
            self._level = tuple(old + 0.35 * (new - old) for old, new in zip(self._level, now_level))
        roll, pitch = self._level
        h, w = frame.shape[:2]
        mid = np.array([w / 2.0, h * 0.47])
        along = np.array([math.cos(roll), -math.sin(roll)])     # roll right: right end goes up
        down = np.array([math.sin(roll), math.cos(roll)])
        lines = []
        for mark in (-10, 0, 10):
            drop = (math.degrees(pitch) - mark) * PX_PER_DEG * k    # nose up: line goes down
            if abs(drop) > 150 * k:
                continue
            at = mid + down * drop
            inner, outer = (45 * k, 200 * k) if mark == 0 else (45 * k, 85 * k)
            for side in (-1, 1):
                lines.append(np.int32([at + along * side * inner, at + along * side * outer]))
        # Fixed drone symbol in the middle.
        x, y, s = int(mid[0]), int(mid[1]), int(16 * k)
        lines.append(np.int32([[x - 2 * s, y], [x - s, y], [x, y + s], [x + s, y], [x + 2 * s, y]]))
        cv2.polylines(frame, lines, False, (0, 0, 0), 4)
        cv2.polylines(frame, lines, False, WHITE, 2, cv2.LINE_AA)

    def draw(self, frame, level_line=True):
        """Draw everything on a BGR frame, in place. level_line=False keeps the middle clear."""
        now = self._clock()
        height, width = frame.shape[:2]
        k = width / float(BASE_W)
        if self._size != (width, height):
            self._size = (width, height)
            self._message_panel = None
            self._build(width, height, k)
            self._next_redraw = 0.0
        if now >= self._next_redraw:
            self._next_redraw = now + 1.0 / REDRAW_HZ
            self._update(now)
            self._redraw(now)
        for panel in self._panels.values():
            panel.lay_on(frame)
        message = self._message_now(width, height, k, now)
        if message is not None:
            message.lay_on(frame)
        if level_line:
            self._draw_level_line(frame, k)
