"""Setting a winch zero, on a simulated ST3215 (no hardware). Run: python tests/test_servo_zero.py"""
import os, sys, io, contextlib, threading, types
ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'); sys.path[:0] = [ROOT, os.path.join(ROOT, 'src')]
import servo_controller as sc

class Servo:
    """reading = (shaft - offset) mod 4096; the offset only changes while torque is off and EEPROM is open"""
    def __init__(s, shaft, ofs=0, torque=1, refuse=False):
        s.shaft = shaft; s.refuse = refuse; s.goal = None; s.pulled = []
        s.r = {sc.STS_OFS_L: ofs, sc.STS_TORQUE_ENABLE: torque, sc.STS_MOVING: 0, sc.STS_LOCK: 1,
               sc.STS_MIN_ANGLE_LIMIT_L: 0, sc.STS_MAX_ANGLE_LIMIT_L: 4095, sc.STS_MODE: 0}
        s.goal = s.read()
    def ofs(s): o = s.r[sc.STS_OFS_L]; return -(o & 2047) if o & 2048 else o
    def read(s): return (s.shaft - s.ofs()) % 4096
    def settle(s):
        if s.r[sc.STS_TORQUE_ENABLE] and s.goal != s.read(): s.pulled.append(s.goal - s.read())

class Bus:
    def __init__(s, servos): s.v = servos
    sts_tohost = lambda s, a, b: -(a & ~(1 << b)) if a & (1 << b) else a
    sts_toscs = lambda s, a, b: (-a | (1 << b)) if a < 0 else a
    getTxRxResult = getRxPacketError = lambda s, r: str(r)
    def ReadPos(s, i): return s.v[i].read(), sc.COMM_SUCCESS, 0
    def write1ByteTxRx(s, i, a, v): s.v[i].r[a] = v; s.v[i].settle(); return sc.COMM_SUCCESS, 0
    def write2ByteTxRx(s, i, a, v):
        x = s.v[i]
        assert not x.r[sc.STS_TORQUE_ENABLE] and not x.r[sc.STS_LOCK], 'EEPROM write with torque on or EEPROM shut'
        if not x.refuse: x.r[a] = v
        return sc.COMM_SUCCESS, 0
    def read1ByteTxRx(s, i, a): return s.v[i].r[a], sc.COMM_SUCCESS, 0
    read2ByteTxRx = read1ByteTxRx
    def unLockEprom(s, i): return s.write1ByteTxRx(i, sc.STS_LOCK, 0)
    def LockEprom(s, i): return s.write1ByteTxRx(i, sc.STS_LOCK, 1)
    def WritePosEx(s, i, p, v, a): s.v[i].goal = p; s.v[i].r[sc.STS_TORQUE_ENABLE] = 1; s.v[i].settle(); return sc.COMM_SUCCESS, 0

def make(s1, s2, armed=False):
    c = sc.ServoController.__new__(sc.ServoController)
    cfg = {'lock': {'st1_pos': 1458, 'st2_pos': 3410}, 'unlock': {'st1_pos': 3812, 'st2_pos': 1219}}
    c.__dict__.update(connected=True, stsHandler=Bus({1: s1, 2: s2}), scsHandler=None, portHandler=None, st_ids=[1, 2], sc_ids=[3, 4],
        servo_protocols={1: 'sts', 2: 'sts', 3: 'scscl', 4: 'scscl'}, st_config={'min': 0, 'max': 4095, 'home': 0}, sc09_configs={},
        _io_lock=threading.Lock(), _sequence_lock=threading.Lock(), vehicle=types.SimpleNamespace(armed=armed),
        load_sequence_config=lambda: cfg, save_sequence_config=lambda n: None, _servo_ids=lambda: [1, 2],
        detect_physical_state=lambda: 'lock', perform_locking=lambda: True, last_state='lock')
    return c, cfg

if __name__ == '__main__':
    sc.time.sleep = lambda s: None
    n = 0
    with contextlib.redirect_stdout(io.StringIO()):
        for shaft in range(0, 4096, 7):                    # every shaft angle, with and without an older offset
            for ofs in (0, 700, 2048 | 900, 2047, 2048 | 2047):
                for torque in (0, 1):
                    v = {1: Servo(shaft, ofs, torque), 2: Servo(shaft, ofs, torque)}; c, cfg = make(v[1], v[2])
                    for i, want, sign, travel in ((1, 300, 1, 2354), (2, 3795, -1, 2191)):
                        r = c.set_zero_position(i); assert r['ok'], r
                        assert abs(v[i].read() - want) <= 1
                        assert not v[i].pulled, 'motor would have moved'
                        assert v[i].r[sc.STS_TORQUE_ENABLE] == torque
                        a = v[i].read(); s0 = v[i].shaft; seen = []
                        for k in range(-150, 3101, 50): v[i].shaft = s0 + sign * k; seen.append(v[i].read())
                        v[i].shaft = s0
                        assert all((y - x) * sign == 50 for x, y in zip(seen, seen[1:])), 'travel crosses 4095/0'
                        k = f'st{i}_pos'; assert cfg['lock'][k] == a and cfg['unlock'][k] == a + sign * travel
                    n += 1
        c.initialize_servos()                              # a restart must keep the zero
        assert abs(v[1].read() - 300) <= 1 and abs(v[2].read() - 3795) <= 1
        s = Servo(1500, 100, refuse=True); c, cfg = make(s, Servo(0)); r = c.set_zero_position(1)
        assert not r['ok'] and s.read() == 1400 and not s.pulled and cfg['lock']['st1_pos'] == 1458
        s = Servo(1500); c, cfg = make(s, Servo(0), armed=True); assert not c.set_zero_position(1)['ok'] and s.ofs() == 0
        c, cfg = make(s, Servo(0)); c._sequence_lock.acquire(); assert not c.set_zero_position(1)['ok'] and s.ofs() == 0
        c._sequence_lock.release(); assert not c.set_zero_position(3)['ok'] and not c._sequence_lock.locked()
        s.r[sc.STS_MOVING] = 1; assert not c.set_zero_position(1)['ok'] and s.ofs() == 0
    print('ok: %d servo positions, restart, refused write, armed, busy, moving, SC09' % n)
