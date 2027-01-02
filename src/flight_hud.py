"""
FPV-style flight data on the live video (and so on the recordings, which copy the stream).

- Middle: level line with pitch marks, speed on the left, height and climb on the right.
- Top right: arrow to home (nose = up), distance and heading.
- Above the strip: warnings from the flight controller (red) and mission steps (white).
- Bottom strip, where the drone's own frame blocks the view anyway: battery, mAh used, armed time,
  waypoint, learned hover throttle, vibration, satellites and lean, plus 60 s graphs of height,
  throttle and current.

The Pi runs hot in flight, so text and graphs are drawn only REDRAW_HZ times a second (telemetry
comes at 4 Hz) and laid over each frame as ready pictures. Only the level line is drawn per frame.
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
BACKGROUND = 0.35         # how much of the picture stays visible behind the strip

WHITE, GREY, LINE_GREY = (255, 255, 255), (185, 185, 185), (90, 90, 90)
FONT = cv2.FONT_HERSHEY_SIMPLEX
RED, GREEN = (70, 70, 255), (120, 255, 120)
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
        self._patches = []           # ready pictures: (x, y, image)
        self._patch_width = 0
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
        """(label, text) for the eight number boxes, row by row."""
        mode = getattr(getattr(self.vehicle, "mode", None), "name", "")
        waypoint = "--"
        if mode in MISSION_MODES:
            total = self._get("waypoints")
            waypoint = _fmt(self._get("waypoint"), "d") + (f"/{total}" if total else "")
        clock = "--" if self._flight_s is None else f"{int(self._flight_s) // 60}:{int(self._flight_s) % 60:02d}"
        return [
            ("BATTERY", _fmt(self._get("volts"), ".1f", " V")),
            ("USED", _fmt(self._used, ".0f", " mAh")),
            ("ARMED TIME", clock),
            ("WAYPOINT", waypoint),
            ("HOVER THR", _fmt(self._get("hover", 3 * HOVER_ASK_S), ".0f", " %")),
            ("VIBRATION", _fmt(self._get("vibe"), ".0f", " m/s2")),
            ("SATS", _fmt(self._get("sats"), "d")),
            ("LEAN", _fmt(self._get("lean"), ".0f", " deg")),
        ]

    # ---- drawing ----
    def _graph(self, strip, x, w, column, title, text, colour, least_span, k, now):
        top, bottom = int(34 * k), int((BASE_H - 10) * k)
        x, w = int(x * k), int(w * k)
        cv2.putText(strip, title, (x, int(22 * k)), FONT, 0.5 * k, GREY, 1, cv2.LINE_AA)
        (tw, _), _ = cv2.getTextSize(text, FONT, 0.65 * k, 2)
        cv2.putText(strip, text, (x + w - tw, int(23 * k)), FONT, 0.65 * k, colour, 2, cv2.LINE_AA)
        cv2.line(strip, (x, bottom), (x + w, bottom), LINE_GREY, 1)
        seen = [row[column] for row in self._history if row[column] is not None]
        if not seen:
            return
        low = min(0.0, min(seen))
        high = max(low + least_span, max(seen))
        runs, run = [], []
        for row in self._history:
            if row[column] is None:          # no data: leave a gap, do not join across it
                runs.append(run)
                run = []
                continue
            px = x + w - int((now - row[0]) / GRAPH_SPAN_S * w)
            run.append((px, bottom - int((row[column] - low) / (high - low) * (bottom - top))))
        runs.append(run)
        lines = [np.array(r, np.int32) for r in runs if len(r) > 1]
        if lines:
            cv2.polylines(strip, lines, False, colour, 2, cv2.LINE_AA)

    def _draw_strip(self, width, k, now):
        strip = np.zeros((int(BASE_H * k), width, 3), np.uint8)
        for i, (label, text) in enumerate(self.values()):
            x, y = int((20 + (i % 4) * 155) * k), int((i // 4) * 54 * k)
            cv2.putText(strip, label, (x, y + int(20 * k)), FONT, 0.45 * k, GREY, 1, cv2.LINE_AA)
            cv2.putText(strip, text, (x, y + int(47 * k)), FONT, 0.74 * k, WHITE, 2, cv2.LINE_AA)
        self._graph(strip, 655, 185, 1, "HEIGHT", _fmt(self._get("height"), ".1f", " m"),
                    (255, 200, 90), 5.0, k, now)
        self._graph(strip, 865, 185, 2, "THROTTLE", _fmt(self._get("throttle"), ".0f", " %"),
                    (90, 220, 120), 60.0, k, now)
        self._graph(strip, 1075, 185, 3, "CURRENT", _fmt(self._get("amps"), ".0f", " A"),
                    (80, 170, 255), 60.0, k, now)
        return strip

    def _side_box(self, label, text, below, k):
        box = np.zeros((int(70 * k), int(130 * k), 3), np.uint8)
        cv2.putText(box, label, (int(8 * k), int(16 * k)), FONT, 0.45 * k, GREY, 1, cv2.LINE_AA)
        cv2.putText(box, text, (int(8 * k), int(43 * k)), FONT, 0.85 * k, WHITE, 2, cv2.LINE_AA)
        cv2.putText(box, below, (int(8 * k), int(62 * k)), FONT, 0.5 * k, GREY, 1, cv2.LINE_AA)
        return box

    def _home_box(self, k):
        box = np.zeros((int(120 * k), int(190 * k), 3), np.uint8)
        away, direction = self.home_vector()
        cx, cy, r = int(48 * k), int(60 * k), int(36 * k)
        cv2.circle(box, (cx, cy), r, GREY, 1, cv2.LINE_AA)
        cv2.line(box, (cx, cy - r - int(5 * k)), (cx, cy - r + int(4 * k)), WHITE, 2)    # nose
        if direction is not None:
            a = math.radians(direction)
            dx, dy = math.sin(a), -math.cos(a)
            tail = (int(cx - dx * r * 0.7), int(cy - dy * r * 0.7))
            tip = (int(cx + dx * r * 0.85), int(cy + dy * r * 0.85))
            cv2.arrowedLine(box, tail, tip, GREEN, max(2, int(3 * k)), cv2.LINE_AA, tipLength=0.4)
        x = int(97 * k)
        cv2.putText(box, "HOME", (x, int(22 * k)), FONT, 0.45 * k, GREY, 1, cv2.LINE_AA)
        cv2.putText(box, _fmt(away, ".0f", " m"), (x, int(46 * k)), FONT, 0.65 * k, WHITE, 2, cv2.LINE_AA)
        cv2.putText(box, "HEADING", (x, int(74 * k)), FONT, 0.45 * k, GREY, 1, cv2.LINE_AA)
        heading = self._get("heading")
        text = "--" if heading is None else f"{int(round(heading)) % 360:03d}"
        cv2.putText(box, text, (x, int(98 * k)), FONT, 0.65 * k, WHITE, 2, cv2.LINE_AA)
        return box

    def _message_box(self, width, k, now):
        if self._message is None or now - self._message[0] > MESSAGE_S:
            return None
        _, text, warning = self._message
        (tw, _), _ = cv2.getTextSize(text, FONT, 0.7 * k, 2)
        box = np.zeros((int(34 * k), min(width, tw + int(24 * k)), 3), np.uint8)
        cv2.putText(box, text, (int(12 * k), int(24 * k)), FONT, 0.7 * k, RED if warning else WHITE, 2, cv2.LINE_AA)
        return box

    def _redraw(self, width, height, k, now):
        strip = self._draw_strip(width, k, now)
        mid_x, mid_y = width // 2, int(height * 0.47)
        speed = self._side_box("SPEED", _fmt(self._get("speed"), ".1f"), "m/s", k)
        alt = self._side_box("HEIGHT m", _fmt(self._get("height"), ".1f"),
                             f"{_fmt(self._get('climb'), '+.1f')} m/s", k)
        side_y = mid_y - speed.shape[0] // 2
        patches = [
            (0, height - strip.shape[0], strip),
            (mid_x - int(230 * k) - speed.shape[1], side_y, speed),
            (mid_x + int(230 * k), side_y, alt),
            (width - int(200 * k), int(92 * k), self._home_box(k)),
        ]
        message = self._message_box(width, k, now)
        if message is not None:
            patches.append(((width - message.shape[1]) // 2, height - strip.shape[0] - int(48 * k), message))
        return patches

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
        cv2.polylines(frame, lines, False, (0, 0, 0), 4, cv2.LINE_AA)
        cv2.polylines(frame, lines, False, GREEN, 2, cv2.LINE_AA)

    def draw(self, frame, level_line=True):
        """Draw everything on a BGR frame, in place. level_line=False keeps the middle clear."""
        now = self._clock()
        height, width = frame.shape[:2]
        k = width / float(BASE_W)
        if now >= self._next_redraw or self._patch_width != width:
            self._next_redraw = now + 1.0 / REDRAW_HZ
            self._patch_width = width
            self._update(now)
            self._patches = self._redraw(width, height, k, now)
        for x, y, image in self._patches:
            part = frame[y:y + image.shape[0], x:x + image.shape[1]]
            cv2.convertScaleAbs(part, dst=part, alpha=BACKGROUND)
            cv2.add(part, image, dst=part)
        if level_line:
            self._draw_level_line(frame, k)
