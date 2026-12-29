import os, sys
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))
from core.dock_weight import parcel_weight_kg, takeoff_block_reason, read_fresh_pwm
from core.config_manager import PARAM_DEFINITIONS

assert parcel_weight_kg(1154) == 1.54 and parcel_weight_kg(1000) == 0.0
assert parcel_weight_kg(0) is None and parcel_weight_kg(None) is None and parcel_weight_kg(999) is None
for pwm in (1000, 1154, 1350): assert takeoff_block_reason(pwm, 3.5) is None, pwm
for pwm in (None, 0, 999, 1351, 1850, 2000, 2500): assert takeoff_block_reason(pwm, 3.5), pwm
assert takeoff_block_reason(2000, 15.0)      # full scale is refused whatever the limit


class Sim:
    """Flight controller that keeps SERVO15; telemetry at 2 Hz; the dock writes every 0.5 s if alive."""
    def __init__(self, held, dock, starts=0.0):
        self.t = 0.0; self.fc = self.servo_15_pwm = held; self.dock = dock; self.starts = starts
    def set_servo(self, ch, pwm):
        assert ch == 15; self.fc = pwm
    def clock(self): return self.t
    def sleep(self, s):
        for _ in range(round(s * 20)):
            self.t = round(self.t + 0.05, 2)
            if self.dock and self.t >= self.starts and round(self.t * 20) % 10 == 3: self.fc = self.dock
            if round(self.t * 20) % 10 == 7: self.servo_15_pwm = self.fc
    def read(self): return read_fresh_pwm(self, sleep=self.sleep, clock=self.clock)

assert Sim(1000, 1154).read() == 1154        # live dock, new weight
assert Sim(1000, 1000).read() == 1000        # live dock, no parcel
assert Sim(1154, None).read() == 0           # dock gone, old value still held
assert Sim(0, 1154, starts=4.0).read() == 1154   # dock joins late
defs = {p['name']: p['default'] for p in PARAM_DEFINITIONS}
assert defs['MAX_PARCEL_WEIGHT_KG'] == 3.5 and defs['DRONE_DRY_WEIGHT_KG'] == 8.5
print("ok: weight, limits, full scale, live/stale/late dock, defaults")
