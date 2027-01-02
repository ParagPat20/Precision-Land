"""
FPV-style flight data on the live video (and so on the recordings, which copy the stream).

Classic FPV look: outlined text and scales straight on the picture, no boxes.
- Top: compass tape with the heading and an H where home is; arrow and distance to home below it.
- Top left: flight mode, battery, current, mAh used, learned hover throttle.
- Top right: armed time, waypoint, satellites, vibration.
- Sides: speed tape (left), height tape with climb rate (right).
- Middle, for a camera that looks straight down with the nose up in the picture: a cross where the
  camera points, a ring on the ground directly below the drone (it moves away from the cross when
  the drone leans) and an arrow from it showing which way the drone moves over the ground.
- Bottom: 60 s graphs of height, throttle, current and battery, then the landing marker and link lines.
- Above the graphs: warnings from the flight controller (red) and mission steps (white).

Colour tells what a number belongs to, in the text and in the graphs alike:
blue = height, amber = current, yellow = battery, green = throttle, pink = navigation, white = the rest.

The Pi runs hot in flight, so the work per frame is kept small: text is redrawn only when it
changes, graphs GRAPH_HZ times a second, and the finished pieces are laid over each frame with
one subtract (dark outline) and one OR (the coloured text). Plain lines, not smoothed ones: they
cost a quarter, and shrinking the picture for the stream smooths them anyway.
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
GRAPH_HZ = 1.0
GRAPH_STEP_S = 0.5        # one graph point per this time (the numbers still follow every redraw)

# BGR
WHITE, GREY = (255, 255, 255), (225, 225, 225)
BLUE, AMBER, GREEN, PINK = (255, 205, 60), (40, 185, 255), (110, 245, 90), (235, 140, 255)
RED, YELLOW = (60, 60, 255), (90, 245, 255)
FONT = cv2.FONT_HERSHEY_SIMPLEX
VIBE_HIGH, VIBE_BAD = 30.0, 60.0      # m/s2, the usual ArduPilot limits
MISSION_MODES = ("AUTO",)
MESSAGE_S = 5.0
SHOWN_INFO = ("Mission:", "PrecLand:", "Reached")   # flight steps worth showing; other info is noise
HOVER_PARAM = "MOT_THST_HOVER"    # the flight controller keeps learning it in the air
HOVER_ASK_S = 5.0
FOCAL_PX = 934.0                  # from the calibration of this camera (opencv/cameraMatrix_imx500_1280x720.txt), at BASE_W
MOVE_PX = 28.0                    # arrow length per m/s, at BASE_W
MOVE_MIN, MOVE_MAX_PX = 0.3, 170.0


def _fmt(value, spec, unit=""):
    if value is None:
        return "--"
    text = format(value, spec)
    if float(text) == 0:            # no "-0.0"
        text = text.replace("-", "")
    return text + unit


def _text(raw):
    if isinstance(raw, bytes):
        raw = raw.decode("ascii", "replace")
    return str(raw).split("\0")[0].strip()


def _offset_m(a, b):
    """(north, east) metres from a to b."""
    north = math.radians(b[0] - a[0]) * 6371000.0
    east = math.radians(b[1] - a[1]) * math.cos(math.radians(a[0])) * 6371000.0
    return north, east

# title, colour, number format, smallest range shown, starts at zero; in the order of the history columns
GRAPHS = (
    ("HEIGHT", BLUE, (".1f", "m"), 5.0, True),
    ("THROTTLE", GREEN, (".0f", "%"), 60.0, True),
    ("CURRENT", AMBER, (".0f", "A"), 60.0, True),
    ("BATTERY", YELLOW, (".1f", "V"), 2.0, False),
)


class Panel:
    """A piece of overlay: `ink` is the coloured drawing, `dark` is what to take off the picture
    first (everything under the ink and its outline; the rest of the picture stays as it is)."""

    def __init__(self, x, y, w, h, k):
        """Place and size in BASE_W units; k scales them to the camera picture."""
        self.x, self.y, self.k = int(x * k), int(y * k), k
        self.ink = np.zeros((int(h * k), int(w * k), 3), np.uint8)
        self.dark = np.zeros_like(self.ink)
        self._shown = {}

    def changed(self, area, what):
        """True (and the area wiped) when `what` is not what the area (x, y, w, h) shows already."""
        if self._shown.get(area) == what:
            return False
        self._shown[area] = what
        x, y, w, h = (int(v * self.k) for v in area)
        self.ink[y:y + h, x:x + w] = 0
        self.dark[y:y + h, x:x + w] = 0
        return True

    def text(self, text, x, y, size, colour, bold=True):
        at, size, t = (int(x * self.k), int(y * self.k)), size * self.k, 2 if bold else 1
        cv2.putText(self.dark, text, at, FONT, size, (255, 255, 255), t + 3)
        cv2.putText(self.ink, text, at, FONT, size, colour, t)

    def lines(self, lines, colour, thickness=2):
        cv2.polylines(self.dark, lines, False, (255, 255, 255), thickness + 2)
        cv2.polylines(self.ink, lines, False, colour, thickness)

    def plate(self, points, colour=WHITE):
        """Outlined box with a half dark inside, for the value a tape points at."""
        shape = np.int32(np.array(points, float) * self.k)
        cv2.fillPoly(self.ink, [shape], (0, 0, 0))
        cv2.fillPoly(self.dark, [shape], (130, 130, 130))
        self.lines([np.vstack([shape, shape[:1]])], colour)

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
        self._history = deque()      # (time, height, throttle, current, volts)
        self._message = None         # (time, text, is a warning)
        self._next_hover_ask = 0.0
        self._glide = None           # smoothed (roll, pitch, forward m/s, right m/s)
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
                h = math.radians(msg.hdg / 100.0)
                north, east = msg.vx / 100.0, msg.vy / 100.0
                self._put("moving", (north * math.cos(h) + east * math.sin(h),
                                     east * math.cos(h) - north * math.sin(h)))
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
            self._history.append((now, self._get("height"), self._get("throttle"),
                                  self._get("amps"), self._get("volts")))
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
        """(name, text, colour) for the two text columns: four on the left, then four on the right."""
        mode = getattr(getattr(self.vehicle, "mode", None), "name", "")
        waypoint = "--"
        if mode in MISSION_MODES:
            total = self._get("waypoints")
            waypoint = _fmt(self._get("waypoint"), "d") + (f"/{total}" if total else "")
        clock = "--:--" if self._flight_s is None else f"{int(self._flight_s) // 60:02d}:{int(self._flight_s) % 60:02d}"
        vibe = self._get("vibe")
        vibe_colour = WHITE if vibe is None or vibe < VIBE_HIGH else YELLOW if vibe < VIBE_BAD else RED
        return [
            ("volts", _fmt(self._get("volts"), ".1f", "V"), YELLOW),
            ("amps", _fmt(self._get("amps"), ".1f", "A"), AMBER),
            ("used", _fmt(self._used, ".0f", "mAh"), AMBER),
            ("hover", "HOV " + _fmt(self._get("hover", 3 * HOVER_ASK_S), ".0f", "%"), GREEN),
            ("time", clock, WHITE),
            ("waypoint", "WP " + waypoint, PINK),
            ("sats", "SAT " + _fmt(self._get("sats"), "d"), PINK),
            ("vibe", "VIB " + _fmt(vibe, ".0f"), vibe_colour),
        ]

    # ---- drawing (all places in BASE_W units; H is the picture height in them) ----
    def _build(self, width, height, k):
        H = height / k
        mid = H * 0.5
        self._panels = {
            "left": Panel(18, 12, 190, 176, k),
            "right": Panel(BASE_W - 168, 12, 160, 142, k),
            "compass": Panel(BASE_W / 2 - 210, 8, 420, 66, k),
            "home": Panel(BASE_W / 2 - 90, 78, 180, 38, k),
            "speed": Panel(190, mid - 125, 100, 250, k),
            "height": Panel(BASE_W - 290, mid - 125, 105, 250, k),
            "climb": Panel(BASE_W - 290, mid + 127, 130, 28, k),
            "graphs": Panel(0, H - 172, BASE_W, 112, k),
            "lines": Panel(0, H - 58, BASE_W, 56, k),
        }
        for i, (title, _, _, _, _) in enumerate(GRAPHS):
            self._panels["graphs"].text(title, 24 + i * 315, 17, 0.5, WHITE)
        self._next_graph = 0.0

    def _graph(self, x, w, column, colour, least_span, from_zero, now):
        panel = self._panels["graphs"]
        k = panel.k
        panel.changed((x - 4, 26, w + 8, 86), now)
        # Corner lines instead of a box, like the tapes.
        panel.lines([np.int32(np.array([[x, 30], [x, 106], [x + w, 106]]) * k)], WHITE, 1)
        seen = [row[column] for row in self._history if row[column] is not None]
        if not seen:
            return
        top, bottom = 33.0, 102.0
        low, high = min(seen), max(seen)
        if from_zero:
            low = min(0.0, low)
        elif high - low < least_span:
            low = (low + high - least_span) / 2.0
        scale = (bottom - top) / (max(low + least_span, high) - low)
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

    def _tape(self, name, value, tick, per_label, px_per_unit, right, colour):
        """Vertical scale that slides past a fixed pointer. `right`: the scale is on the right edge."""
        panel = self._panels[name]
        w, h = 100, 250
        if not panel.changed((0, 0, w + 5, h), None if value is None else round(value, 1)):
            return
        mid, edge, inward = h / 2.0, (w - 4 if right else 4), (-1 if right else 1)
        if value is not None:
            ticks = []
            first = math.ceil((value - (mid - 12) / px_per_unit) / tick)
            last = math.floor((value + (mid - 12) / px_per_unit) / tick)
            for n in range(first, last + 1):
                y = mid - (n * tick - value) * px_per_unit
                if abs(y - mid) < 26 or (n < 0 and name == "speed"):     # pointer box; no speed below 0
                    continue
                labelled = n % per_label == 0
                ticks.append(np.int32(np.array([[edge, y], [edge + inward * (18 if labelled else 9), y]]) * panel.k))
                if labelled:
                    text = f"{n * tick:g}"
                    tw = cv2.getTextSize(text, FONT, 0.55 * panel.k, 2)[0][0] / panel.k
                    panel.text(text, edge - 26 - tw if right else edge + 26, y + 7, 0.55, WHITE)
            if ticks:
                panel.lines(ticks, WHITE)
        tip, near, far = edge, edge + inward * 14, edge + inward * 88
        panel.plate([[tip, mid], [near, mid - 18], [far, mid - 18], [far, mid + 18], [near, mid + 18]])
        text = _fmt(value, ".1f")
        tw = cv2.getTextSize(text, FONT, 0.75 * panel.k, 2)[0][0] / panel.k
        panel.text(text, (near + far - tw) / 2.0, mid + 9, 0.75, colour)

    def _compass(self, heading, home_bearing):
        panel = self._panels["compass"]
        shown = None if heading is None else (int(round(heading)) % 360,
                                              None if home_bearing is None else int(round(home_bearing)) % 360)
        if not panel.changed((0, 0, 420, 66), shown):
            return
        mid, px_per_deg = 210.0, 4.0
        if heading is not None:
            ticks = []
            for deg in range(0, 360, 15):
                off = (deg - heading + 180.0) % 360.0 - 180.0
                x = mid + off * px_per_deg
                if abs(off) > 48 or abs(x - mid) < 58:
                    continue
                big = deg % 30 == 0
                ticks.append(np.int32(np.array([[x, 6], [x, 24 if big else 15]]) * panel.k))
                if big:
                    text = "NESW"[deg // 90] if deg % 90 == 0 else f"{deg // 10:02d}"
                    tw = cv2.getTextSize(text, FONT, 0.55 * panel.k, 2)[0][0] / panel.k
                    panel.text(text, x - tw / 2.0, 44, 0.55, WHITE)
            if ticks:
                panel.lines(ticks, WHITE)
            if home_bearing is not None:
                off = (home_bearing - heading + 180.0) % 360.0 - 180.0
                x = mid + max(-48.0, min(48.0, off)) * px_per_deg      # at the end = further that way
                panel.text("H", x - 7, 63, 0.55, PINK)
        panel.plate([[mid - 42, 4], [mid + 42, 4], [mid + 42, 42], [mid - 42, 42]])
        text = "---" if heading is None else f"{int(round(heading)) % 360:03d}"
        tw = cv2.getTextSize(text, FONT, 0.85 * panel.k, 2)[0][0] / panel.k
        panel.text(text, mid - tw / 2.0, 33, 0.85, WHITE)

    def _home_line(self, away, direction):
        panel = self._panels["home"]
        step = None if direction is None else int(round(direction / 3.0)) * 3    # finer is not visible
        if panel.changed((0, 0, 38, 38), step) and step is not None:
            c, n = math.cos(math.radians(step)), math.sin(math.radians(step))
            shape = np.array([[0, 13], [0, -14], [-8, -5], [0, -14], [8, -5]], float)
            panel.lines([np.int32((shape @ np.array([[c, n], [-n, c]]) + (19, 19)) * panel.k)], PINK)
        panel.value((40, 2, 140, 32), _fmt(away, ".0f", "m"), 0.7, PINK)

    def _redraw(self, now):
        values = self.values()
        left, right = self._panels["left"], self._panels["right"]
        armed = bool(getattr(self.vehicle, "armed", False))
        mode = getattr(getattr(self.vehicle, "mode", None), "name", "UNKNOWN")
        left.value((0, 0, 190, 34), mode if armed else f"{mode} DIS", 0.75, WHITE if armed else AMBER)
        for i, (_, text, colour) in enumerate(values[:4]):
            left.value((0, 34 + i * 35, 190, 34), text, 0.75, colour)
        for i, (_, text, colour) in enumerate(values[4:]):
            right.value((0, i * 35, 160, 34), text, 0.75, colour, right=True)

        heading = self._get("heading")
        away, direction = self.home_vector()
        self._compass(heading, None if direction is None else heading + direction)
        self._home_line(away, direction)
        height, climb = self._get("height"), self._get("climb")
        self._tape("speed", self._get("speed"), 1.0, 5, 12.0, False, WHITE)
        self._tape("height", height, 1.0, 5, 12.0, True, BLUE)
        self._panels["climb"].value((0, 0, 130, 27), f"{_fmt(climb, '+.1f')}m/s", 0.55, BLUE)

        latest = self._history[-1]
        for i, (_, colour, spec, _, _) in enumerate(GRAPHS):
            self._panels["graphs"].value((140 + i * 315, 0, 164, 26), _fmt(latest[i + 1], *spec), 0.6, colour, right=True)
        if now >= self._next_graph:
            self._next_graph = now + 1.0 / GRAPH_HZ
            for i, (_, colour, _, least_span, from_zero) in enumerate(GRAPHS):
                self._graph(24 + i * 315, 280, i + 1, colour, least_span, from_zero, now)

    def _message_now(self, width, height, k, now):
        """Panel with the latest message, or None. Warnings get a red plate, so they stand out."""
        if self._message is None or now - self._message[0] > MESSAGE_S:
            return None
        _, text, warning = self._message
        if self._message_panel is None or self._message_panel[0] != (text, warning):
            w = min(BASE_W, cv2.getTextSize(text, FONT, 0.7 * k, 2)[0][0] / k + 24)
            panel = Panel((BASE_W - w) / 2, height / k - 216, w, 34, k)
            if warning:
                panel.dark[:] = 255
                panel.ink[:] = (40, 40, 200)
            panel.text(text, 12, 24, 0.7, WHITE)
            self._message_panel = ((text, warning), panel)
        return self._message_panel[1]

    def _below(self, roll, pitch):
        """Picture offset (right, down) in BASE_W units of the ground point directly below."""
        # "Down" seen from the leaning drone: forward, right, down.
        fwd, right, down = -math.sin(pitch), math.sin(roll) * math.cos(pitch), math.cos(roll) * math.cos(pitch)
        down = max(down, 0.3)
        return FOCAL_PX * right / down, -FOCAL_PX * fwd / down

    def _draw_middle(self, frame, k):
        attitude, moving = self._get("attitude"), self._get("moving")
        if attitude is None:
            self._glide = None
            return
        target = attitude + (moving or (0.0, 0.0))
        # Telemetry comes at 4 Hz: glide towards it so nothing jumps.
        if self._glide is None:
            self._glide = target
        else:
            self._glide = tuple(old + 0.35 * (new - old) for old, new in zip(self._glide, target))
        roll, pitch, fwd, right = self._glide
        mid = np.array([BASE_W / 2.0, frame.shape[0] / k / 2.0])
        below = np.clip(self._below(roll, pitch), (-340, -230), (340, 165))    # stay clear of tapes and graphs
        at = mid + below
        lines = [np.array([mid + (a, b), mid + (c, d)]) for a, b, c, d in
                 ((-22, 0, -7, 0), (7, 0, 22, 0), (0, -22, 0, -7), (0, 7, 0, 22))]
        arrow = []
        speed = math.hypot(fwd, right)
        if moving is not None and speed >= MOVE_MIN:
            way = np.array([right, -fwd]) / speed
            side = np.array([-way[1], way[0]])
            tip = at + way * (17 + min(speed * MOVE_PX, MOVE_MAX_PX))
            arrow = [np.array([at + way * 15, tip]),
                     np.array([tip - way * 13 + side * 8, tip, tip - way * 13 - side * 8])]
        scaled = lambda items: [np.int32(points * k) for points in items]
        centre, radius = tuple(int(v) for v in at * k), int(14 * k)
        cv2.polylines(frame, scaled(lines + arrow), False, (0, 0, 0), 5)
        cv2.circle(frame, centre, radius, (0, 0, 0), 5)
        cv2.polylines(frame, scaled(lines), False, WHITE, 2)
        cv2.circle(frame, centre, radius, GREEN, 2)
        if arrow:
            cv2.polylines(frame, scaled(arrow), False, GREEN, 2)

    def draw(self, frame, marker=None, link=None, middle=True):
        """Draw everything on a BGR frame, in place.

        marker, link: (text, colour) for the two lines at the bottom.
        middle=False keeps the middle clear.
        """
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
        for y, size, line in ((0, 0.65, marker), (28, 0.55, link)):
            if line is not None:
                self._panels["lines"].value((20, y, BASE_W - 40, 28), line[0], size, line[1])
        for panel in self._panels.values():
            panel.lay_on(frame)
        message = self._message_now(width, height, k, now)
        if message is not None:
            message.lay_on(frame)
        if middle:
            self._draw_middle(frame, k)
