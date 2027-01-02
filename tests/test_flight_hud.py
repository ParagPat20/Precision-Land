import os, sys, types
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))
import numpy as np
from flight_hud import FlightHud, Panel, WHITE

NS = types.SimpleNamespace


class Vehicle:
    def __init__(self):
        self.armed, self.mode, self.cb = False, NS(name="LOITER"), {}
        self.target_system = self.target_component = 1
        self.asked = []
        self.message_factory = NS(param_request_read_encode=lambda *a: a)
    def send_mavlink(self, msg): self.asked.append((t[0], msg[2]))
    def add_message_listener(self, name, cb): self.cb[name] = cb
    def send(self, name, **fields): self.cb[name](self, name, NS(**fields))


t = [100.0]
v = Vehicle()
hud = FlightHud(v, clock=lambda: t[0])


def telemetry(lat=230000000, mah=1000, volts=24100):
    v.send("VFR_HUD", groundspeed=4.0, climb=-0.5, throttle=40)
    v.send("SYS_STATUS", voltage_battery=volts, current_battery=5530)
    v.send("BATTERY_STATUS", id=0, current_consumed=mah)
    v.send("GLOBAL_POSITION_INT", lat=lat, lon=720000000, relative_alt=10200, hdg=9000, vx=0, vy=400)
    v.send("ATTITUDE", roll=0.1, pitch=0.0)
    v.send("MISSION_CURRENT", seq=3, total=7)
    v.send("GPS_RAW_INT", satellites_visible=24)
    v.send("VIBRATION", vibration_x=3.0, vibration_y=12.0, vibration_z=5.0)
    v.send("PARAM_VALUE", param_id="MOT_THST_HOVER", param_value=0.36)


def shown_now():
    return {label: text for label, text, _ in hud.values()}


def look():
    frame = np.full((720, 1280, 3), 200, np.uint8)
    hud.draw(frame)
    return shown_now(), frame


def changed(frame, y0, y1, x0, x1):
    return bool((frame[y0:y1, x0:x1] != 200).any())


# Nothing received yet: dashes, no crash, no level line, and the top-left text area stays free
shown, frame = look()
assert shown == {"volts": "--", "amps": "--", "used": "--", "hover": "HOV --", "time": "--:--",
                 "waypoint": "WP --", "sats": "SAT --", "vibe": "VIB --"}, shown
assert not changed(frame, 300, 420, 500, 780)         # nothing in the middle without attitude
assert (frame == 200).all(axis=2).mean() > 0.9 and not v.asked   # no boxes: the picture stays visible

telemetry(); t[0] += 1
look()
assert not v.asked                                   # disarmed: nothing is asked
v.armed = True; telemetry(); t[0] += 1
look()
t[0] += 65; telemetry(lat=230009000, mah=1850)       # 0.0009 deg north = 100 m
shown, frame = look()
assert shown == {"volts": "24.1V", "amps": "55.3A", "used": "850mAh", "hover": "HOV 36%", "time": "01:05",
                 "waypoint": "WP --", "sats": "SAT 24", "vibe": "VIB 12"}, shown
away, direction = hud.home_vector()
assert round(away) == 100 and round(direction) == 90, (away, direction)   # home south, nose east: to the right
assert changed(frame, 300, 420, 500, 780)
assert [name for _, name in v.asked] == [b"MOT_THST_HOVER"] * 2            # one per look, never in a burst
v.mode = NS(name="AUTO")
assert shown_now()["waypoint"] == "WP 3/7"
v.send("MISSION_CURRENT", seq=3)                     # older firmware sends no total
assert shown_now()["waypoint"] == "WP 3"

# The camera looks down, nose up in the picture. Nose up 0.1 rad: it looks forward, so the spot
# below is lower in the picture. Roll right: it looks left, so the spot below is to the right.
x, y = hud._below(0.0, 0.1); assert abs(x) < 1e-6 and 92 < y < 95, (x, y)
x, y = hud._below(0.1, 0.0); assert 92 < x < 95 and abs(y) < 1e-6, (x, y)
# Nose east (90), moving east = forward; moving north = left
assert [round(v, 3) for v in hud._get("moving")] == [4.0, 0.0]
v.send("GLOBAL_POSITION_INT", lat=230009000, lon=720000000, relative_alt=10200, hdg=9000, vx=200, vy=0)
assert [round(a, 3) + 0.0 for a in hud._get("moving")] == [0.0, -2.0]


def arrow_side(vx, vy):
    hud._glide = None
    v.send("ATTITUDE", roll=0.0, pitch=0.0)
    v.send("GLOBAL_POSITION_INT", lat=230009000, lon=720000000, relative_alt=10200, hdg=9000, vx=vx, vy=vy)
    f = np.zeros((720, 1280, 3), np.uint8)
    hud._draw_middle(f, 1.0)
    rows, cols = np.nonzero(f.any(axis=2))
    return cols.mean() - 640, rows.mean() - 360
assert arrow_side(0, 400)[1] < -10                   # forward = up in the picture
assert arrow_side(-400, 0)[0] > 10                   # south with the nose east = right
assert max(map(abs, arrow_side(0, 0))) < 1           # standing still: no arrow

# Messages: warnings stay, mission steps do not hide them, chatter is ignored
v.send("STATUSTEXT", severity=6, text="ChibiOS: d103983f"); assert hud._message is None
v.send("STATUSTEXT", severity=6, text="Mission: 3 WP"); assert hud._message[1] == "Mission: 3 WP"
v.send("STATUSTEXT", severity=4, text="Battery 1 low")
v.send("STATUSTEXT", severity=6, text="Mission: 4 Land"); assert hud._message[1:] == ("Battery 1 low", True)

# Link to the flight controller lost: no frozen numbers
t[0] += 20
shown, _ = look()
assert (shown["volts"], shown["waypoint"], shown["hover"], shown["sats"]) == ("--", "WP --", "HOV --", "SAT --"), shown
assert hud.home_vector() == (None, None)

# Landed: time and mAh stay readable; the next arming starts again
v.armed = False; telemetry(mah=1900); t[0] += 1; look(); t[0] += 30; telemetry(mah=1900)
shown, _ = look()
assert shown["time"] == "01:25" and shown["used"] == "850mAh", shown
v.armed = True; look(); t[0] += 1; telemetry(mah=1900); look(); t[0] += 1; telemetry(mah=1905)
shown, _ = look()
assert shown["time"] == "00:01" and shown["used"] == "5mAh", shown
assert hud.home_vector() == (0.0, None)

# Program restarted in the air: start point and time are unknown, so not invented
hud = FlightHud(v, clock=lambda: t[0]); telemetry(); look(); t[0] += 1
shown, _ = look()
assert (shown["time"], shown["used"]) == ("--:--", "--") and hud.home_vector() == (None, None), shown

for w, h in ((640, 360), (960, 540), (1280, 720), (640, 480)):   # camera sizes
    hud.draw(np.zeros((h, w, 3), np.uint8), marker=("SEARCHING PAD", WHITE), link=("LINK", WHITE))
# A new text must fully replace the old one, and an unchanged one must not be drawn again
a, b = Panel(0, 0, 200, 40, 1.0), Panel(0, 0, 200, 40, 1.0)
for text in ("88888 mAh", "1 V"): a.value((3, 5, 150, 30), text, 0.74, WHITE)
b.value((3, 5, 150, 30), "1 V", 0.74, WHITE)
assert (a.ink == b.ink).all() and (a.dark == b.dark).all()
a.ink[:] = 7
a.value((3, 5, 150, 30), "1 V", 0.74, WHITE)
assert (a.ink == 7).all()
print("flight HUD: all checks passed")
