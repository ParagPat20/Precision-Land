"""Raspberry Pi temperature and throttling monitor.

Reads the SoC temperature and the firmware's throttle flags every few seconds so the rest
of the stack can show them (HUD, app status), warn with the buzzer, and refuse to start a
mission while the Pi is already slowing itself down. Inside a closed drone body the Pi can
reach its 85 C limit, where the firmware lowers the clock and marker detection gets slower.
"""
import subprocess
import threading
import time

TEMP_PATH = "/sys/class/thermal/thermal_zone0/temp"

WARN_TEMP_C = 80.0         # buzzer warning above this
WARN_CLEAR_C = 75.0        # warning re-arms once it has cooled below this
WARN_REPEAT_S = 60.0       # repeat the buzzer warning this often while still hot
MISSION_MAX_TEMP_C = 82.0  # refuse a new mission at or above this

# vcgencmd get_throttled bits (current state; bits 16-19 are "has happened since boot")
UNDERVOLTAGE_NOW = 1 << 0
FREQ_CAPPED_NOW = 1 << 1
THROTTLED_NOW = 1 << 2
SOFT_TEMP_LIMIT_NOW = 1 << 3


class PiThermalMonitor(threading.Thread):
    def __init__(self, on_overheat=None, interval_s=2.0):
        super().__init__(name="PiThermalMonitor", daemon=True)
        self.on_overheat = on_overheat   # called with the temperature when a warning fires
        self.interval_s = interval_s
        self.temp_c = None
        self.flags = None                # throttle flags from vcgencmd, None if unknown
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._warned = False
        self._last_warn = 0.0
        self._last_flags_logged = None

    @staticmethod
    def _read_temp():
        try:
            with open(TEMP_PATH) as f:
                return int(f.read().strip()) / 1000.0
        except Exception:
            return None

    @staticmethod
    def _read_flags():
        try:
            out = subprocess.run(["vcgencmd", "get_throttled"], capture_output=True,
                                 text=True, timeout=2).stdout
            return int(out.strip().split("=")[1], 16)
        except Exception:
            return None

    def snapshot(self):
        with self._lock:
            return self.temp_c, self.flags

    def throttling_now(self):
        """True while the firmware is lowering the clock because of heat."""
        _, flags = self.snapshot()
        return flags is not None and bool(flags & (THROTTLED_NOW | SOFT_TEMP_LIMIT_NOW))

    def mission_block_reason(self):
        """Why a mission should not start now, or None."""
        temp, flags = self.snapshot()
        if flags is not None and flags & (THROTTLED_NOW | SOFT_TEMP_LIMIT_NOW):
            return f"Pi is overheating and throttling ({temp:.0f} C)" if temp else \
                "Pi is overheating and throttling"
        if temp is not None and temp >= MISSION_MAX_TEMP_C:
            return f"Pi is too hot ({temp:.0f} C, limit {MISSION_MAX_TEMP_C:.0f} C)"
        return None

    def hud_text(self):
        """Short text for the video HUD, e.g. 'CPU:70C' or 'CPU:83C HOT'."""
        temp, flags = self.snapshot()
        if temp is None:
            return "CPU:--"
        text = f"CPU:{temp:.0f}C"
        if self.throttling_now():
            text += " THROTTLED"
        elif temp >= WARN_TEMP_C:
            text += " HOT"
        if flags is not None and flags & UNDERVOLTAGE_NOW:
            text += " LOW-V"
        return text

    def status_payload(self):
        """Fields for the app's status node."""
        temp, flags = self.snapshot()
        payload = {}
        if temp is not None:
            payload["pi_temp_c"] = round(temp, 1)
        if flags is not None:
            payload["pi_throttled"] = bool(flags & (THROTTLED_NOW | SOFT_TEMP_LIMIT_NOW))
            payload["pi_undervoltage"] = bool(flags & UNDERVOLTAGE_NOW)
            payload["pi_throttle_flags"] = hex(flags)
        return payload

    def run(self):
        print("[THERMAL] Pi temperature monitor started", flush=True)
        while not self._stop.is_set():
            temp = self._read_temp()
            flags = self._read_flags()
            with self._lock:
                self.temp_c = temp
                self.flags = flags

            if flags is not None and (flags & 0xF) != self._last_flags_logged:
                if flags & 0xF:
                    print(f"[THERMAL] Throttle flags now {hex(flags)} "
                          f"(temp {temp if temp is not None else '?'} C)", flush=True)
                elif self._last_flags_logged:
                    print("[THERMAL] Throttling cleared", flush=True)
                self._last_flags_logged = flags & 0xF

            if temp is not None:
                now = time.time()
                if temp >= WARN_TEMP_C and (not self._warned or now - self._last_warn >= WARN_REPEAT_S):
                    self._warned = True
                    self._last_warn = now
                    print(f"[THERMAL] WARNING: Pi at {temp:.1f} C", flush=True)
                    if self.on_overheat:
                        try:
                            self.on_overheat(temp)
                        except Exception as e:
                            print(f"[THERMAL] Overheat callback failed: {e}", flush=True)
                elif self._warned and temp < WARN_CLEAR_C:
                    self._warned = False
                    print(f"[THERMAL] Pi cooled to {temp:.1f} C", flush=True)
            self._stop.wait(self.interval_s)

    def stop(self):
        self._stop.set()
