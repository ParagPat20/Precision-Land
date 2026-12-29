import sys
import os
import glob
import time
import threading
import traceback
import math

def check_emergency_stop():
    """
    Non-blocking check for keyboard keypress (Spacebar, 'q', 's', ESC, or any key) on Windows/Linux.
    Allows instant emergency stop during active motor movement loops.
    """
    if os.name == 'nt':
        try:
            import msvcrt
            if msvcrt.kbhit():
                msvcrt.getch()
                return True
        except Exception:
            pass
    else:
        try:
            import select
            import termios
            import tty
            fd = sys.stdin.fileno()
            old_settings = termios.tcgetattr(fd)
            try:
                tty.setraw(fd)
                rlist, _, _ = select.select([sys.stdin], [], [], 0.0)
                if rlist:
                    sys.stdin.read(1)
                    return True
            finally:
                termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
        except Exception:
            pass
    return False

# Add STServo SDK to the path
_SDK_ROOT_1 = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "STServo_Python"))
_SDK_ROOT_2 = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
for path in [_SDK_ROOT_1, _SDK_ROOT_2]:
    if path not in sys.path:
        sys.path.append(path)

_SDK_IMPORT_ERROR = None
try:
    from STservo_sdk import *
except ImportError:
    try:
        from STServo_Python.STservo_sdk import *
    except ImportError as e:
        _SDK_IMPORT_ERROR = e

# =========================================================================
# CENTRALIZED SERVO SEQUENCE CONFIGURATION
# Matches STServo_Python/servo_sequences.json
# =========================================================================
# Servo ID 1 & 2 (ST3215 Dual Lid Lifters)
DEFAULT_LID1_LOCK_POS   = 1450
DEFAULT_LID1_UNLOCK_POS = 4000
DEFAULT_LID2_LOCK_POS   = 3450
DEFAULT_LID2_UNLOCK_POS = 500
DEFAULT_LID_SPEED       = 2400
DEFAULT_LID_ACC         = 50
DEFAULT_LID_TOLERANCE   = 70
DEFAULT_LID_THRESHOLD   = 250   # Threshold distance from target (ticks) to trigger latches

# Servo ID 3 & 4 (SC09 Locking Latches / Kadi)
DEFAULT_LATCH3_LOCK_POS   = 520
DEFAULT_LATCH3_UNLOCK_POS = 675
DEFAULT_LATCH4_LOCK_POS   = 700
DEFAULT_LATCH4_UNLOCK_POS = 550
DEFAULT_LATCH_SPEED       = 1500

DEFAULT_SEQUENCE_CONFIG = {
    "lock": {
        "st1_pos": DEFAULT_LID1_LOCK_POS,
        "st2_pos": DEFAULT_LID2_LOCK_POS,
        "st_speed": DEFAULT_LID_SPEED,
        "st_acc": DEFAULT_LID_ACC,
        "st_tol": DEFAULT_LID_TOLERANCE,
        "st_threshold": DEFAULT_LID_THRESHOLD,
        "sc3_pos": DEFAULT_LATCH3_LOCK_POS,
        "sc4_pos": DEFAULT_LATCH4_LOCK_POS,
        "sc_speed": DEFAULT_LATCH_SPEED
    },
    "unlock": {
        "st1_pos": DEFAULT_LID1_UNLOCK_POS,
        "st2_pos": DEFAULT_LID2_UNLOCK_POS,
        "st_speed": DEFAULT_LID_SPEED,
        "st_acc": DEFAULT_LID_ACC,
        "st_tol": DEFAULT_LID_TOLERANCE,
        "sc3_pos": DEFAULT_LATCH3_UNLOCK_POS,
        "sc4_pos": DEFAULT_LATCH4_UNLOCK_POS,
        "sc_speed": DEFAULT_LATCH_SPEED
    }
}

# "Set Zero": what a winch encoder reads with the lid closed. Not 0 itself: one tick below 0
# reads 4095, and the winch would then drive almost a full turn the wrong way. The gap leaves room
# for closing a little past the lock position.
LID_ZERO_LOW = 300      # winch that counts up while opening
LID_ZERO_HIGH = 3795    # winch that counts down while opening

# Absolute Physical Mechanical Limits to prevent over-travel
SERVO_LIMITS = {
    1: (0, 4095),   # Servo 1 (ST3215 Dual Lid 1)
    2: (0, 4095),   # Servo 2 (ST3215 Dual Lid 2)
    3: (0, 1023),   # Servo 3 (SC09 Latch 3)
    4: (0, 1023)    # Servo 4 (SC09 Latch 4)
}
# --------------------------------------------------------


def resolve_servo_port(manual_port=None):
    """
    Resolve the STServo serial bus for Linux/RPi first, while keeping Windows
    development usable. Set JECH_SERVO_PORT or pass --servo-port to override.
    """
    if manual_port and str(manual_port).strip().lower() not in ("auto", "none", ""):
        return manual_port

    env_port = os.environ.get("JECH_SERVO_PORT")
    if env_port and str(env_port).strip().lower() not in ("auto", "none", ""):
        return env_port

    if os.name == "nt":
        return "COM21"

    by_id_patterns = [
        "/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B14110734-if00",
        "/dev/serial/by-id/usb-1a86_USB_Single_Serial_*-if00",
        "/dev/serial/by-id/*1a86*USB*Single*Serial*",
        "/dev/serial/by-id/*CH340*",
        "/dev/serial/by-id/*ch341*",
        "/dev/serial/by-id/*QinHeng*",
        "/dev/serial/by-id/*CP210*",
        "/dev/serial/by-id/*Silicon_Labs*",
        "/dev/serial/by-id/*FTDI*",
        "/dev/serial/by-id/*USB*Serial*",
    ]
    candidates = []
    for pattern in by_id_patterns:
        candidates.extend(sorted(glob.glob(pattern)))
    candidates.extend(sorted(glob.glob("/dev/ttyUSB*")))
    candidates.extend(sorted(glob.glob("/dev/ttyACM*")))
    candidates.extend(["/dev/serial0", "/dev/ttyAMA0"])

    seen = set()
    for candidate in candidates:
        if candidate in seen:
            continue
        seen.add(candidate)
        name = os.path.basename(candidate).lower()
        if "pixhawk" in name or "ardupilot" in name or "prolific" in name:
            continue
        if os.path.exists(candidate):
            return candidate

    return "/dev/serial0"

class ServoController:
    """
    Manages ST3215 and SC09 servos for Precision Landing.
    The working servo_tool.py setup uses the STS packet handler for all IDs,
    so this controller follows that bus protocol unless changed later.
    ID 1: ST3215
    ID 2 & 3: SC09
    
    Payload trigger: flight-controller output PAYLOAD_SERVO_CHANNEL (AUX, default SERVO9):
    - HIGH (> 1500): Unlocking sequence
    - LOW (<= 1500): Locking sequence
    """
    def __init__(self, vehicle, port_name=None, baudrate=1000000, is_mission_active_cb=None):
        if _SDK_IMPORT_ERROR is not None:
            raise ImportError(f"STservo_sdk is not available: {_SDK_IMPORT_ERROR}")

        self.vehicle = vehicle
        self._port_request = port_name
        self.port_name = resolve_servo_port(port_name)
        self._port_real = None
        self._last_port_check = 0.0
        self.baudrate = baudrate
        self.is_mission_active_cb = is_mission_active_cb
        
        self.portHandler = None
        self.stsHandler = None
        self.scsHandler = None
        self.packetHandler = None
        self.connected = False
        
        self.st_ids = [1, 2]
        self.sc_ids = [3, 4]
        self.st3215_id = 1
        self.sc09_ids = [3, 4]
        self.st_config = {"min": 0, "max": 4095, "home": 0}
        self.sc09_configs = {3: {"min": 0, "max": 1023}, 4: {"min": 0, "max": 1023}}
        self.servo_protocols = {1: "sts", 2: "sts", 3: "scscl", 4: "scscl"}
        
        self._running = False
        self._thread = None
        self._io_lock = threading.Lock()
        
        # State tracking to avoid redundant writes
        self.st3215_locked = False
        self.sc09_locked = False

        # State file for persistence across Pi reboots
        self.state_file = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "servo_state.json"))
        
        # Lock sequence state variables
        # Payload lock/unlock signal: an AUX flight-controller output (default SERVO9).
        # Outputs 1-8 are never used: on the hexacopter outputs 1-6 drive the motors, and a
        # motor crossing 1500 us in flight would unlock the payload.
        self.trigger_channel = self._resolve_trigger_channel()
        self.trigger_raw = 0
        self.last_trigger_rx_time = 0
        self.last_stream_request_time = 0
        self.sequence_active = False
        # Lock and unlock sequences must never overlap (flight controller, web tool and
        # startup can all request one). A later request waits for the running one.
        self._sequence_lock = threading.Lock()
        
        # Drone autonomy mode flag (can be paused via WebTool to stop flight control interference)
        self.drone_mode_enabled = True

        saved_st = self._load_saved_state()
        self.last_triggered_state = saved_st
        self.last_state = saved_st

        # Register MAVLink message listener for the payload trigger output
        if self.vehicle:
            try:
                self.vehicle.add_message_listener('SERVO_OUTPUT_RAW', self._servo_output_listener)
                print(f"[SERVO] Registered SERVO_OUTPUT_RAW listener for SERVO{self.trigger_channel}.")
            except Exception as e:
                print(f"[SERVO] Warning: Failed to add SERVO_OUTPUT_RAW message listener: {e}")

        self._connect()

    def pause_drone_mode(self):
        """Disables MAVLink automatic servo trigger loop so operator can manually test servos."""
        self.drone_mode_enabled = False
        print("[SERVO] Drone autonomy servo monitoring PAUSED.")
        return {"ok": True, "drone_mode_active": False, "message": "Drone autonomy servo monitoring PAUSED. Servos ready for manual testing."}

    def resume_drone_mode(self):
        """Re-enables MAVLink automatic servo trigger loop for autonomous drone flight."""
        self.drone_mode_enabled = True
        print("[SERVO] Drone autonomy servo monitoring RESUMED.")
        return {"ok": True, "drone_mode_active": True, "message": "Drone autonomy servo monitoring RESUMED. Autonomous flight active."}

    def _load_saved_state(self):
        try:
            if os.path.exists(self.state_file):
                import json
                with open(self.state_file, 'r') as f:
                    data = json.load(f)
                    st = data.get("last_state", "lock")
                    if st in ["lock", "unlock"]:
                        return st
        except Exception as e:
            print(f"[SERVO] Note: Failed to read state file {self.state_file}: {e}")
        return "lock"

    def _save_state(self, state):
        try:
            import json
            data = {"last_state": state, "updated_at": time.time()}
            with open(self.state_file, 'w') as f:
                json.dump(data, f, indent=2)
        except Exception as e:
            print(f"[SERVO] Warning: Failed to write state file {self.state_file}: {e}")

    def load_sequence_config(self):
        """
        Loads sequence settings from config_manager (or servo_sequences.json if present),
        otherwise uses configured default constants.
        """
        import json
        config = json.loads(json.dumps(DEFAULT_SEQUENCE_CONFIG))

        # 1. Pull dynamic overrides from config_manager if available
        try:
            from core.config_manager import config_manager
            config["lock"]["st1_pos"] = int(config_manager.get("SERVO_1_LOCK_POS", DEFAULT_LID1_LOCK_POS))
            config["lock"]["st2_pos"] = int(config_manager.get("SERVO_2_LOCK_POS", DEFAULT_LID2_LOCK_POS))
            config["lock"]["sc3_pos"] = int(config_manager.get("SERVO_3_LOCK_POS", DEFAULT_LATCH3_LOCK_POS))
            config["lock"]["sc4_pos"] = int(config_manager.get("SERVO_4_LOCK_POS", DEFAULT_LATCH4_LOCK_POS))
            config["lock"]["st_speed"] = int(config_manager.get("SERVO_ST_SPEED", DEFAULT_LID_SPEED))
            config["lock"]["sc_speed"] = int(config_manager.get("SERVO_SC_SPEED", DEFAULT_LATCH_SPEED))

            config["unlock"]["st1_pos"] = int(config_manager.get("SERVO_1_UNLOCK_POS", DEFAULT_LID1_UNLOCK_POS))
            config["unlock"]["st2_pos"] = int(config_manager.get("SERVO_2_UNLOCK_POS", DEFAULT_LID2_UNLOCK_POS))
            config["unlock"]["sc3_pos"] = int(config_manager.get("SERVO_3_UNLOCK_POS", DEFAULT_LATCH3_UNLOCK_POS))
            config["unlock"]["sc4_pos"] = int(config_manager.get("SERVO_4_UNLOCK_POS", DEFAULT_LATCH4_UNLOCK_POS))
            config["unlock"]["st_speed"] = int(config_manager.get("SERVO_ST_SPEED", DEFAULT_LID_SPEED))
            config["unlock"]["sc_speed"] = int(config_manager.get("SERVO_SC_SPEED", DEFAULT_LATCH_SPEED))
        except Exception:
            pass

        # 2. Check json overrides if on disk
        possible_paths = [
            os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "STServo_Python", "servo_sequences.json")),
            os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "servo_sequences.json")),
            os.path.abspath(os.path.join(os.path.dirname(__file__), "servo_sequences.json")),
            os.path.abspath("servo_sequences.json"),
            os.path.abspath("STServo_Python/servo_sequences.json"),
        ]
        for path in possible_paths:
            if os.path.exists(path):
                try:
                    with open(path, 'r') as f:
                        data = json.load(f)
                        if "lock" in data and isinstance(data["lock"], dict):
                            config["lock"].update(data["lock"])
                        if "unlock" in data and isinstance(data["unlock"], dict):
                            config["unlock"].update(data["unlock"])
                        break
                except Exception as e:
                    print(f"[SERVO] Warning reading sequence config from {path}: {e}")
        return config

    def detect_physical_state(self):
        """
        Detects physical lock state on reboot by reading magnetic encoder feedback of all 4 servos.
        Falls back to saved state file if serial communication fails.
        """
        if not self.connected:
            return self._load_saved_state()

        try:
            seq_cfg = self.load_sequence_config()
            lock_c = seq_cfg["lock"]
            unlock_c = seq_cfg["unlock"]
            
            l_st1 = lock_c.get("st1_pos", DEFAULT_LID1_LOCK_POS)
            l_st2 = lock_c.get("st2_pos", DEFAULT_LID2_LOCK_POS)
            l_sc3 = lock_c.get("sc3_pos", DEFAULT_LATCH3_LOCK_POS)
            l_sc4 = lock_c.get("sc4_pos", DEFAULT_LATCH4_LOCK_POS)

            u_st1 = unlock_c.get("st1_pos", DEFAULT_LID1_UNLOCK_POS)
            u_st2 = unlock_c.get("st2_pos", DEFAULT_LID2_UNLOCK_POS)
            u_sc3 = unlock_c.get("sc3_pos", DEFAULT_LATCH3_UNLOCK_POS)
            u_sc4 = unlock_c.get("sc4_pos", DEFAULT_LATCH4_UNLOCK_POS)

            with self._io_lock:
                pos1, r1, _ = self.stsHandler.ReadPos(1)
                pos2, r2, _ = self.stsHandler.ReadPos(2)
                pos3, r3, _ = self.scsHandler.ReadPos(3)
                pos4, r4, _ = self.scsHandler.ReadPos(4)

            score_lock = 0
            score_unlock = 0
            valid_reads = 0

            if r1 == COMM_SUCCESS and 0 <= pos1 <= 4095:
                if abs(pos1 - l_st1) < abs(pos1 - u_st1): score_lock += 1
                else: score_unlock += 1
                valid_reads += 1

            if r2 == COMM_SUCCESS and 0 <= pos2 <= 4095:
                if abs(pos2 - l_st2) < abs(pos2 - u_st2): score_lock += 1
                else: score_unlock += 1
                valid_reads += 1

            if r3 == COMM_SUCCESS and 0 <= pos3 <= 1023:
                if abs(pos3 - l_sc3) < abs(pos3 - u_sc3): score_lock += 1
                else: score_unlock += 1
                valid_reads += 1

            if r4 == COMM_SUCCESS and 0 <= pos4 <= 1023:
                if abs(pos4 - l_sc4) < abs(pos4 - u_sc4): score_lock += 1
                else: score_unlock += 1
                valid_reads += 1

            if valid_reads >= 2:
                detected = 'lock' if score_lock >= score_unlock else 'unlock'
                print(f"[SERVO] Hardware encoder check on boot: P1={pos1}, P2={pos2}, P3={pos3}, P4={pos4} -> Detected: '{detected}'")
                self._save_state(detected)
                return detected
        except Exception as e:
            print(f"[SERVO] Note: Encoder check fallback to state file: {e}")

        return self._load_saved_state()

    def _port_is_dead(self):
        """True when the USB servo adapter has gone or come back as a new device.

        A USB drop (power dip, loose cable) re-creates the adapter as a new ttyACMn, and the
        by-id link moves to it, while our open file still points at the old, dead device."""
        if not self.connected or self.portHandler is None:
            return True
        try:
            real = os.path.realpath(self.port_name)
        except Exception:
            return True
        if not os.path.exists(real) or (self._port_real and real != self._port_real):
            return True
        ser = getattr(self.portHandler, "ser", None)
        if ser is not None:
            try:
                ser.in_waiting  # raises OSError on a device that has gone away
            except Exception:
                return True
        return False

    def check_port_and_reconnect(self, interval=2.0):
        """Reopen the servo port if the adapter dropped off USB. Rate-limited; safe to call often."""
        now = time.time()
        if now - self._last_port_check < interval:
            return
        self._last_port_check = now
        if self.sequence_active:
            return
        with self._io_lock:
            if not self._port_is_dead():
                return
            old = self.port_name
            if self.portHandler is not None:
                try:
                    self.portHandler.closePort()
                except Exception:
                    pass
            self.connected = False
            try:
                self.port_name = resolve_servo_port(self._port_request)
            except Exception as e:
                print(f"[SERVO] Port lost ({old}); adapter not found yet: {e}")
                return
            if not self.port_name or not os.path.exists(self.port_name):
                return
            if self.port_name in ("/dev/serial0", "/dev/ttyAMA0") and old not in ("/dev/serial0", "/dev/ttyAMA0"):
                # The USB adapter is still re-enumerating: don't fall back to the Pi's UART.
                self.port_name = old
                return
            print(f"[SERVO] Servo adapter dropped off USB; reopening {self.port_name}...")
            self._connect()

    def _connect(self):
        self.connected = False
        try:
            try:
                self._port_real = os.path.realpath(self.port_name)
            except Exception:
                self._port_real = None
            self.portHandler = PortHandler(self.port_name)
            self.stsHandler = sts(self.portHandler)
            self.scsHandler = scscl(self.portHandler)
            self.packetHandler = self.stsHandler
            
            if not self.portHandler.openPort():
                print(f"[SERVO] Error: Failed to open port {self.port_name}")
                return
                
            if not self.portHandler.setBaudRate(self.baudrate):
                print(f"[SERVO] Error: Failed to set baudrate to {self.baudrate}")
                return
                
            print(f"[SERVO] Successfully connected to {self.port_name} at {self.baudrate} bps")
            self.connected = True
        except Exception as e:
            print(f"[SERVO] Connection exception: {e}")
            self.connected = False

    def _handler_for(self, sid):
        return self.scsHandler if self.servo_protocols.get(int(sid)) == "scscl" else self.stsHandler

    def _is_sts(self, sid):
        return self.servo_protocols.get(int(sid), "sts") == "sts"

    def _is_st3215(self, sid):
        return int(sid) in self.st_ids

    def _servo_ids(self):
        return [1, 2, 3, 4]

    def _config_for(self, sid):
        sid = int(sid)
        if self._is_sts(sid):
            return self.st_config
        return self.sc09_configs.get(sid, {"min": 0, "max": 1023})

    def _home_position_for(self, sid):
        cfg = self._config_for(sid)
        if self._is_sts(sid):
            return 2048
        return (int(cfg.get("min", 0)) + int(cfg.get("max", 1023))) // 2

    def _clamp_position(self, sid, position):
        cfg = self._config_for(sid)
        default_max = 4095 if self._is_sts(sid) else 1023
        low = int(cfg.get("min", 0))
        high = int(cfg.get("max", default_max))
        if low > high:
            low, high = high, low
        return max(low, min(high, int(position)))

    def _normalize_config(self, st_config=None, sc09_configs=None):
        st_src = st_config or {}
        sc_src = sc09_configs or {}
        self.st_config = {
            "min": int(st_src.get("min", self.st_config.get("min", 0))),
            "max": int(st_src.get("max", self.st_config.get("max", 4095))),
            "home": int(st_src.get("home", self.st_config.get("home", 0))),
        }
        for sid in self.sc_ids:
            src = sc_src.get(sid, sc_src.get(str(sid), self.sc09_configs.get(sid, {})))
            self.sc09_configs[sid] = {
                "min": int(src.get("min", self.sc09_configs.get(sid, {}).get("min", 0))),
                "max": int(src.get("max", self.sc09_configs.get(sid, {}).get("max", 1023))),
            }

    def get_config(self):
        return {
            "st3215_1": dict(self.st_config),
            "st3215_2": dict(self.st_config),
            "sc09_3": dict(self.sc09_configs.get(3, {"min": 0, "max": 1023})),
            "sc09_4": dict(self.sc09_configs.get(4, {"min": 0, "max": 1023})),
            "st3215": dict(self.st_config),
            "protocols": dict(self.servo_protocols),
        }

    def _result_ok(self, sid, operation, result, error, handler=None):
        handler = handler or self._handler_for(sid)
        if result != COMM_SUCCESS:
            if result == COMM_PORT_BUSY and self.portHandler:
                # Auto-heal stuck portHandler.is_using flag
                self.portHandler.is_using = False
            print(f"[SERVO] ID {sid} {operation} failed: {handler.getTxRxResult(result)}")
            return False
        if error:
            print(f"[SERVO] ID {sid} {operation} servo error: {handler.getRxPacketError(error)}")
            return False
        return True

    def _write1(self, sid, address, value, operation):
        handler = self._handler_for(sid)
        result, error = handler.write1ByteTxRx(sid, address, value)
        return self._result_ok(sid, operation, result, error, handler)

    def _write2(self, sid, address, value, operation):
        handler = self._handler_for(sid)
        result, error = handler.write2ByteTxRx(sid, address, value)
        return self._result_ok(sid, operation, result, error, handler)

    def _unlock_eprom(self, sid):
        handler = self._handler_for(sid)
        result, error = handler.unLockEprom(sid)
        return self._result_ok(sid, "EEPROM unlock", result, error, handler)

    def _lock_eprom(self, sid):
        handler = self._handler_for(sid)
        result, error = handler.LockEprom(sid)
        return self._result_ok(sid, "EEPROM lock", result, error, handler)

    def _read1(self, sid, address):
        handler = self._handler_for(sid)
        value, result, error = handler.read1ByteTxRx(sid, address)
        if not self._result_ok(sid, f"read address {address}", result, error, handler):
            return None
        return value

    def _read2(self, sid, address):
        handler = self._handler_for(sid)
        value, result, error = handler.read2ByteTxRx(sid, address)
        if not self._result_ok(sid, f"read address {address}", result, error, handler):
            return None
        return value

    def initialize_servos(self, st_config=None, sc09_configs=None):
        """
        Sets the home position offset, max and min positions for all servos.
        st_config: dict with 'min', 'max', 'home'
        sc09_configs: dict mapping sid to dict with 'min', 'max'
        """
        if not self.connected:
            print("[SERVO] Cannot initialize: Not connected.")
            return

        self._normalize_config(st_config, sc09_configs)

        print(f"[SERVO] Initializing Servos (IDs: {self._servo_ids()})...")
        for sid in self._servo_ids():
            try:
                with self._io_lock:
                    handler = self._handler_for(sid)
                    is_sts = self._is_sts(sid)
                    torque_addr = STS_TORQUE_ENABLE if is_sts else SCSCL_TORQUE_ENABLE
                    min_addr = STS_MIN_ANGLE_LIMIT_L if is_sts else SCSCL_MIN_ANGLE_LIMIT_L
                    max_addr = STS_MAX_ANGLE_LIMIT_L if is_sts else SCSCL_MAX_ANGLE_LIMIT_L
                    
                    if is_sts:
                        sid_min = self.st_config.get("min", 0)
                        sid_max = self.st_config.get("max", 4095)
                    else:
                        sc_cfg = self.sc09_configs.get(sid, {"min": 0, "max": 1023})
                        sid_min = sc_cfg.get("min", 0)
                        sid_max = sc_cfg.get("max", 1023)

                    # Writing EEPROM needs torque off. Only do it when the stored limits
                    # differ: a restart (even in flight) must never let a loaded latch go limp.
                    # The zero offset (STS_OFS_L) belongs to set_zero_position and stays as stored:
                    # rewriting it here would undo the zero on every restart.
                    needs_eeprom = (
                        self._read2(sid, min_addr) != sid_min
                        or self._read2(sid, max_addr) != sid_max
                    )

                    if not needs_eeprom:
                        print(f"[SERVO] Servo ID {sid}: limits already stored, keeping torque on.")
                    else:
                        if not self._write1(sid, torque_addr, 0, "disable torque"):
                            continue
                        if not self._unlock_eprom(sid):
                            continue

                        if not self._write2(sid, min_addr, sid_min, "write min angle"):
                            self._lock_eprom(sid)
                            continue
                        if not self._write2(sid, max_addr, sid_max, "write max angle"):
                            self._lock_eprom(sid)
                            continue

                        time.sleep(0.05)
                        if not self._lock_eprom(sid):
                            continue

                    # Put ST servos into Position Control Mode (Mode 0) and enable holding torque
                    if is_sts:
                        self._write1(sid, STS_MODE, 0, "set position mode")
                        result, error = handler.write1ByteTxRx(sid, STS_TORQUE_ENABLE, 1)
                    else:
                        result, error = handler.write1ByteTxRx(sid, SCSCL_TORQUE_ENABLE, 1)

                    if not self._result_ok(sid, "initialize torque state", result, error, handler):
                        continue

                print(f"[SERVO] Servo ID {sid} initialized in Position Mode.")
            except Exception as e:
                print(f"[SERVO] Error initializing servo ID {sid}: {e}")
                if hasattr(self, "portHandler") and self.portHandler:
                    self.portHandler.is_using = False

        # Detect current physical state on boot/restart using magnetic encoders & state file
        boot_state = self.detect_physical_state()
        self.last_state = boot_state
        self.last_triggered_state = boot_state

        # Startup sequence: Perform state-aware locking check
        def startup_locking_thread():
            print(f"[SERVO] Startup state check: Mechanism is '{self.last_state}'. Verifying lock state...")
            self.perform_locking()

        threading.Thread(target=startup_locking_thread, daemon=True, name="ServoStartupLocking").start()

    def set_torque(self, sid, enable):
        if not self.connected:
            return {"ok": False, "error": "not connected"}
        sid = int(sid)
        state = 1 if enable else 0
        try:
            with self._io_lock:
                torque_addr = STS_TORQUE_ENABLE if self._is_sts(sid) else SCSCL_TORQUE_ENABLE
                ok = self._write1(sid, torque_addr, state, "set torque")
            return {"ok": ok, "id": sid, "torque": bool(enable)}
        except Exception as e:
            print(f"[SERVO] Error setting torque for ID {sid}: {e}")
            return {"ok": False, "id": sid, "error": str(e)}

    def set_all_torque(self, enable):
        results = [self.set_torque(sid, enable) for sid in self._servo_ids()]
        return {"ok": all(item.get("ok") for item in results), "results": results}

    def move_servo(self, sid, position, speed=None, acc=50):
        if not self.connected:
            return {"ok": False, "error": "not connected"}
        sid = int(sid)
        position = self._clamp_position(sid, position)
        speed = int(speed if speed is not None else (2400 if self._is_sts(sid) else 500))
        acc = int(acc)
        handler = self._handler_for(sid)
        try:
            with self._io_lock:
                if self._is_sts(sid):
                    if not self._write1(sid, STS_MODE, 0, "set position mode"):
                        return {"ok": False, "id": sid, "error": "failed to set position mode"}
                    result, error = handler.WritePosEx(sid, position, speed, acc)
                else:
                    result, error = handler.WritePos(sid, position, 0, speed)
                ok = self._result_ok(sid, "move", result, error, handler)
            return {"ok": ok, "id": sid, "position": position, "speed": speed, "acc": acc}
        except Exception as e:
            if self.portHandler:
                self.portHandler.is_using = False
            print(f"[SERVO] Error moving ID {sid}: {e}")
            return {"ok": False, "id": sid, "error": str(e)}

    def move_home(self, sid=None):
        ids = self._servo_ids() if sid in (None, "all") else [int(sid)]
        results = [self.move_servo(item, self._home_position_for(item)) for item in ids]
        return {"ok": all(item.get("ok") for item in results), "results": results}

    def jog(self, sid, delta, speed=None):
        """Step-jog a servo by relative delta ticks (e.g. +50, -50)."""
        sid = int(sid)
        st = self._read_status_one(sid)
        if not st.get("ok") or st.get("position") is None:
            return {"ok": False, "error": f"Could not read current position of servo {sid}"}
        curr = st["position"]
        new_pos = self._clamp_position(sid, curr + int(delta))
        return self.move_servo(sid, new_pos, speed=speed)

    def relax_all(self):
        """Turns off holding torque on all 4 servos so operator can manipulate lids/latches by hand."""
        return self.set_all_torque(False)

    def hold_all(self):
        """Reads live positions of all servos and locks holding torque at their exact positions."""
        results = []
        for sid in self._servo_ids():
            st = self._read_status_one(sid)
            if st.get("ok") and st.get("position") is not None:
                self.set_torque(sid, True)
                res = self.move_servo(sid, st["position"], speed=1500)
                results.append({"id": sid, "held_pos": st["position"], "ok": res.get("ok", False)})
            else:
                results.append({"id": sid, "ok": False, "error": "Offline"})
        return {"ok": True, "servos": results}

    def save_sequence_config(self, new_config):
        """Persists sequence settings to servo_sequences.json and syncs with config_manager."""
        import json
        cfg = json.loads(json.dumps(DEFAULT_SEQUENCE_CONFIG))
        current = self.load_sequence_config()
        cfg["lock"].update(current.get("lock", {}))
        cfg["unlock"].update(current.get("unlock", {}))
        if isinstance(new_config, dict):
            if "lock" in new_config and isinstance(new_config["lock"], dict):
                cfg["lock"].update(new_config["lock"])
            if "unlock" in new_config and isinstance(new_config["unlock"], dict):
                cfg["unlock"].update(new_config["unlock"])

        # 1. Save to JSON files (both in STServo_Python and root)
        paths_to_save = [
            os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "STServo_Python", "servo_sequences.json")),
            os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "servo_sequences.json")),
        ]
        for p in paths_to_save:
            try:
                os.makedirs(os.path.dirname(p), exist_ok=True)
                with open(p, 'w', encoding='utf-8') as f:
                    json.dump(cfg, f, indent=2)
                print(f"[SERVO] Saved sequence config to {p}")
            except Exception as e:
                print(f"[SERVO] Warning saving {p}: {e}")

        # 2. Sync directly with config_manager
        try:
            from core.config_manager import config_manager
            lk = cfg.get("lock", {})
            un = cfg.get("unlock", {})
            if "st1_pos" in lk: config_manager.set("SERVO_1_LOCK_POS", int(lk["st1_pos"]))
            if "st2_pos" in lk: config_manager.set("SERVO_2_LOCK_POS", int(lk["st2_pos"]))
            if "sc3_pos" in lk: config_manager.set("SERVO_3_LOCK_POS", int(lk["sc3_pos"]))
            if "sc4_pos" in lk: config_manager.set("SERVO_4_LOCK_POS", int(lk["sc4_pos"]))
            if "st_speed" in lk: config_manager.set("SERVO_ST_SPEED", int(lk["st_speed"]))
            if "sc_speed" in lk: config_manager.set("SERVO_SC_SPEED", int(lk["sc_speed"]))

            if "st1_pos" in un: config_manager.set("SERVO_1_UNLOCK_POS", int(un["st1_pos"]))
            if "st2_pos" in un: config_manager.set("SERVO_2_UNLOCK_POS", int(un["st2_pos"]))
            if "sc3_pos" in un: config_manager.set("SERVO_3_UNLOCK_POS", int(un["sc3_pos"]))
            if "sc4_pos" in un: config_manager.set("SERVO_4_UNLOCK_POS", int(un["sc4_pos"]))
            config_manager.save()
            print("[SERVO] Synced sequence config with config_manager parameters.")
        except Exception as ce:
            print(f"[SERVO] Warning updating config_manager: {ce}")

        return {"ok": True, "config": cfg}

    def capture_live_as_sequence(self, seq_key='lock'):
        """Teach-In: reads current live encoder positions of all 4 servos and sets as sequence target."""
        seq_key = str(seq_key).lower().strip()
        if seq_key not in ['lock', 'unlock']:
            return {"ok": False, "error": f"Invalid sequence key: {seq_key}"}

        cfg = self.load_sequence_config()
        sub = cfg.get(seq_key, {})
        captured = {}

        for sid in [1, 2, 3, 4]:
            st = self._read_status_one(sid)
            if st.get("ok") and st.get("position") is not None:
                pos = int(st["position"])
                if sid == 1:
                    sub["st1_pos"] = pos
                    captured["st1_pos"] = pos
                elif sid == 2:
                    sub["st2_pos"] = pos
                    captured["st2_pos"] = pos
                elif sid == 3:
                    sub["sc3_pos"] = pos
                    captured["sc3_pos"] = pos
                elif sid == 4:
                    sub["sc4_pos"] = pos
                    captured["sc4_pos"] = pos

        cfg[seq_key] = sub
        self.save_sequence_config(cfg)
        return {"ok": True, "sequence": seq_key, "captured": captured, "config": cfg}

    def reset_home_position(self, sid=None):
        """
        Reset saved home calibration. ST3215 supports a home offset register;
        SC09 home is defined as the midpoint of its configured min/max range.
        """
        ids = self._servo_ids() if sid in (None, "all") else [int(sid)]
        results = []
        for item in ids:
            if self._is_st3215(item):
                self.st_config["home"] = 0
                try:
                    with self._io_lock:
                        self._write1(item, STS_TORQUE_ENABLE, 0, "disable torque")
                        unlocked = self._unlock_eprom(item)
                        ok = False
                        if unlocked:
                            ok = self._write2(item, STS_OFS_L, 0, "reset home offset")
                            time.sleep(0.1)
                            self._lock_eprom(item)
                    move = self.move_servo(item, self._home_position_for(item))
                    results.append({"ok": ok and move.get("ok", False), "id": item, "home": 0, "move": move})
                except Exception as e:
                    if self.portHandler:
                        self.portHandler.is_using = False
                    results.append({"ok": False, "id": item, "error": str(e)})
            else:
                move = self.move_servo(item, self._home_position_for(item))
                results.append({"ok": move.get("ok", False), "id": item, "home": self._home_position_for(item), "move": move})
        return {"ok": all(item.get("ok") for item in results), "results": results}

    def set_zero_position(self, sid):
        """
        Call with the lid closed. Stores a zero offset in the ST3215 so that this position reads
        LID_ZERO_LOW or LID_ZERO_HIGH and the whole lid travel stays inside one encoder turn.
        The motor does not move. The lock target becomes this position and the unlock target
        keeps its old distance from it.
        """
        sid = int(sid)
        if not self.connected:
            return {"ok": False, "error": "not connected"}
        if not self._is_st3215(sid):
            return {"ok": False, "id": sid, "error": "Only the ST3215 winches (ID 1 and 2) can store a zero"}
        if self.vehicle is not None and getattr(self.vehicle, "armed", False):
            return {"ok": False, "id": sid, "error": "Drone is armed: zero not changed"}
        if not self._sequence_lock.acquire(blocking=False):
            return {"ok": False, "id": sid, "error": "A lock or unlock sequence is running"}
        try:
            cfg = self.load_sequence_config()
            key = f"st{sid}_pos"
            travel = int(cfg["unlock"][key]) - int(cfg["lock"][key])
            want = LID_ZERO_LOW if travel >= 0 else LID_ZERO_HIGH
            with self._io_lock:
                handler = self._handler_for(sid)
                before, result, error = handler.ReadPos(sid)
                ofs_old_raw = self._read2(sid, STS_OFS_L)
                torque = self._read1(sid, STS_TORQUE_ENABLE)
                moving = self._read1(sid, STS_MOVING)
                if not self._result_ok(sid, "read position", result, error, handler) or None in (ofs_old_raw, torque, moving):
                    return {"ok": False, "id": sid, "error": f"Could not read servo {sid}: zero not changed"}
                if moving:
                    return {"ok": False, "id": sid, "error": f"Servo {sid} is moving: zero not changed"}
                # reading = shaft - offset, within one turn of 4096; the register holds +-2047
                offset = (before + handler.sts_tohost(ofs_old_raw, 11) - want + 2048) % 4096 - 2048
                offset = max(-2047, offset)

                def store(raw):
                    if not self._write1(sid, STS_TORQUE_ENABLE, 0, "disable torque") or not self._unlock_eprom(sid):
                        return None
                    ok = self._write2(sid, STS_OFS_L, raw, "write zero offset")
                    time.sleep(0.1)
                    ok = self._lock_eprom(sid) and ok
                    time.sleep(0.05)
                    pos, res, err = handler.ReadPos(sid)
                    return pos if ok and self._result_ok(sid, "read position", res, err, handler) else None

                after = store(handler.sts_toscs(offset, 11))
                good = after is not None and abs(after - want) <= 20
                if not good:
                    after = store(ofs_old_raw)
                # The old goal now points somewhere else. Overwrite it before torque can come back on.
                goal_ok = False
                if after is not None:
                    result, error = handler.WritePosEx(sid, self._clamp_position(sid, after), 300, 20)
                    goal_ok = self._result_ok(sid, "set goal to live position", result, error, handler)
                self._write1(sid, STS_TORQUE_ENABLE, 1 if torque and goal_ok else 0, "restore torque")
            if not good:
                return {"ok": False, "id": sid, "error": f"Servo {sid} did not accept the new zero (it now reads {after})"}

            cfg["lock"][key] = after
            cfg["unlock"][key] = self._clamp_position(sid, after + travel)
            self.save_sequence_config(cfg)
            print(f"[SERVO] ID {sid} zero set: {before} -> {after} (offset {offset}). "
                  f"Lock={after}, unlock={cfg['unlock'][key]}")
            return {"ok": goal_ok, "id": sid, "before": before, "position": after, "offset": offset,
                    "lock": after, "unlock": cfg["unlock"][key],
                    **({} if goal_ok else {"error": "Zero stored, but the goal was not: torque left off"})}
        except Exception as e:
            if self.portHandler:
                self.portHandler.is_using = False
            print(f"[SERVO] Error setting zero of ID {sid}: {e}")
            return {"ok": False, "id": sid, "error": str(e)}
        finally:
            self._sequence_lock.release()

    def read_status(self, sid=None):
        ids = self._servo_ids() if sid in (None, "all") else [int(sid)]
        if getattr(self, "sequence_active", False):
            # Fast return during active motion sequence to prevent half-duplex bus collision
            servos = []
            for item in ids:
                is_st = self._is_st3215(item)
                servos.append({
                    "ok": True,
                    "id": item,
                    "model": "ST3215" if is_st else "SC09",
                    "position": None,
                    "speed": None,
                    "moving": 1,
                    "sequence_active": True
                })
            return {"ok": True, "servos": servos, "config": self.get_config(), "busy": True}
        return {"ok": True, "servos": [self._read_status_one(item) for item in ids], "config": self.get_config()}

    def _read_status_one(self, sid):
        sid = int(sid)
        is_sts = self._is_sts(sid)
        handler = self._handler_for(sid)
        torque_addr = STS_TORQUE_ENABLE if is_sts else SCSCL_TORQUE_ENABLE
        voltage_addr = STS_PRESENT_VOLTAGE if is_sts else SCSCL_PRESENT_VOLTAGE
        temp_addr = STS_PRESENT_TEMPERATURE if is_sts else SCSCL_PRESENT_TEMPERATURE
        load_addr = STS_PRESENT_LOAD_L if is_sts else SCSCL_PRESENT_LOAD_L
        current_addr = STS_PRESENT_CURRENT_L if is_sts else SCSCL_PRESENT_CURRENT_L
        moving_addr = STS_MOVING if is_sts else SCSCL_MOVING
        try:
            with self._io_lock:
                pos, spd, result, error = handler.ReadPosSpeed(sid)
                ok = self._result_ok(sid, "read position/speed", result, error, handler)
                payload = {
                    "ok": ok,
                    "id": sid,
                    "model": "ST3215" if is_sts else "SC09",
                    "position": pos if ok else None,
                    "speed": spd if ok else None,
                    "home_position": self._home_position_for(sid),
                    "torque": self._read1(sid, torque_addr),
                    "voltage_v": None,
                    "temperature_c": self._read1(sid, temp_addr),
                    "load": self._read2(sid, load_addr),
                    "current": self._read2(sid, current_addr),
                    "moving": self._read1(sid, moving_addr),
                }
                volts = self._read1(sid, voltage_addr)
                payload["voltage_v"] = None if volts is None else volts / 10.0
                if self._is_st3215(sid):
                    ofs = self._read2(sid, STS_OFS_L)
                    payload["home_offset"] = None if ofs is None else handler.sts_tohost(ofs, 11)
                if is_sts:
                    payload["mode"] = self._read1(sid, STS_MODE)
                return payload
        except Exception as e:
            if self.portHandler:
                self.portHandler.is_using = False
            return {"ok": False, "id": sid, "error": str(e)}

    def request_servo_output_raw_stream(self):
        if not self.vehicle:
            return
        try:
            print("[SERVO] Explicitly requesting SERVO_OUTPUT_RAW streams from Flight Controller...")
            # Method 1: MAV_CMD_SET_MESSAGE_INTERVAL (preferred in MAVLink 2)
            # Message ID 36 is SERVO_OUTPUT_RAW
            # 100000 microseconds = 10Hz (100ms interval)
            msg1 = self.vehicle.message_factory.command_long_encode(
                0, 0,    # target system, target component
                511,     # MAV_CMD_SET_MESSAGE_INTERVAL
                0,       # confirmation
                36,      # param 1: Message ID (36 for SERVO_OUTPUT_RAW)
                100000,  # param 2: Interval in microseconds
                0, 0, 0, 0, 0 # param 3-7
            )
            self.vehicle.send_mavlink(msg1)
            
            # Method 2: Legacy REQUEST_DATA_STREAM (fallback for MAVLink 1)
            # Stream ID 3 is MAV_DATA_STREAM_RAW_CONTROLLER (contains SERVO_OUTPUT_RAW)
            # 10Hz, start/stop = 1 (start)
            msg2 = self.vehicle.message_factory.request_data_stream_encode(
                0, 0,    # target system, target component
                3,       # MAV_DATA_STREAM_RAW_CONTROLLER
                10,      # rate (Hz)
                1        # start/stop (1 = start)
            )
            self.vehicle.send_mavlink(msg2)
        except Exception as e:
            print(f"[SERVO] Error requesting MAVLink streams: {e}")

    @staticmethod
    def _resolve_trigger_channel():
        try:
            from core.config_manager import config_manager
            channel = int(config_manager.get("PAYLOAD_SERVO_CHANNEL", 9))
        except Exception:
            channel = 9
        if not 9 <= channel <= 16:
            print(f"[SERVO] [WARNING] PAYLOAD_SERVO_CHANNEL={channel} is a motor/main output. Using SERVO9.")
            channel = 9
        print(f"[SERVO] Payload trigger channel: SERVO{channel} (SERVO_OUTPUT_RAW servo{channel}_raw)")
        return channel

    def _servo_output_listener(self, vehicle, name, message):
        # SERVO_OUTPUT_RAW with port 0 carries outputs 1-16 (9-16 are MAVLink 2 extensions);
        # ignore other port groups, whose fields describe different outputs.
        if getattr(message, 'port', 0) != 0:
            return
        value = getattr(message, f'servo{self.trigger_channel}_raw', None)
        if value is None:
            return
        self.trigger_raw = int(value)
        self.last_trigger_rx_time = time.time()

    def _clamp_wiggle(self, sid, target, wiggle_dir):
        limits = SERVO_LIMITS.get(sid)
        if not limits:
            return target + (100 * wiggle_dir)
        wiggle_target = target + (100 * wiggle_dir)
        return max(limits[0], min(limits[1], wiggle_target))

    def robust_move_st_single(self, sid, target, speed, acc, timeout=10.0):
        print(f"[SERVO] Moving Servo {sid} to {target} (timeout {timeout}s)...")
        start_time = time.time()
        
        with self._io_lock:
            self._write1(sid, STS_TORQUE_ENABLE, 1, "enable torque")
            self.stsHandler.WritePosEx(sid, target, speed, acc)
        
        last_pos = -1
        start_pos = None
        stuck_count = 0
        wiggle_dir = 1
        
        while time.time() - start_time < timeout:
            time.sleep(0.3)
            
            with self._io_lock:
                pos, res, error = self.stsHandler.ReadPos(sid)
            
            if res == COMM_SUCCESS:
                if start_pos is None:
                    start_pos = pos
                print(f"  [ID {sid}] Current Pos: {pos} | Target: {target} (Start: {start_pos})")
                
                is_reached = False
                if start_pos is not None:
                    if target < start_pos:
                        is_reached = (pos <= target + 30)
                    else:
                        is_reached = (pos >= target - 30)
                else:
                    is_reached = (abs(pos - target) <= 30)
                    
                if is_reached:
                    print(f"  -> Servo {sid} reached target!")
                    return True
                    
                if abs(pos - last_pos) < 3:
                    stuck_count += 1
                    if stuck_count >= 2:
                        wiggle_target = self._clamp_wiggle(sid, target, wiggle_dir)
                        print(f"  [ID {sid}] JAM DETECTED! Jiggling target to {wiggle_target} to build momentum...")
                        with self._io_lock:
                            self._write1(sid, STS_TORQUE_ENABLE, 1, "enable torque")
                            self.stsHandler.WritePosEx(sid, int(wiggle_target), speed, acc)
                        wiggle_dir *= -1
                        stuck_count = 0
                else:
                    stuck_count = 0
                last_pos = pos
            else:
                print(f"  [ID {sid}] Failed to read position (possibly resetting)...")
        print(f"  -> Timeout reached for Servo {sid}! Did not reach {target}.")
        return False

    def robust_move_sc_single(self, sid, target, speed, timeout=10.0):
        print(f"[SERVO] Moving SC Servo {sid} to {target} (timeout {timeout}s)...")
        start_time = time.time()
        
        with self._io_lock:
            self._write1(sid, SCSCL_TORQUE_ENABLE, 1, "enable torque")
            self.scsHandler.WritePos(sid, target, 0, speed)
        
        last_pos = -1
        start_pos = None
        stuck_count = 0
        wiggle_dir = 1
        
        while time.time() - start_time < timeout:
            time.sleep(0.3)
            
            with self._io_lock:
                pos, res, error = self.scsHandler.ReadPos(sid)
            
            if res == COMM_SUCCESS:
                if start_pos is None:
                    start_pos = pos
                print(f"  [ID {sid}] Current Pos: {pos} | Target: {target} (Start: {start_pos})")
                
                is_reached = False
                if start_pos is not None:
                    if target < start_pos:
                        is_reached = (pos <= target + 15)
                    else:
                        is_reached = (pos >= target - 15)
                else:
                    is_reached = (abs(pos - target) <= 15)
                    
                if is_reached:
                    print(f"  -> SC Servo {sid} reached target!")
                    return True
                    
                if abs(pos - last_pos) < 3:
                    stuck_count += 1
                    if stuck_count >= 2:
                        wiggle_target = self._clamp_wiggle(sid, target, wiggle_dir)
                        print(f"  [ID {sid}] JAM DETECTED! Jiggling target to {wiggle_target} to build momentum...")
                        with self._io_lock:
                            self._write1(sid, SCSCL_TORQUE_ENABLE, 1, "enable torque")
                            self.scsHandler.WritePos(sid, int(wiggle_target), 0, speed)
                        wiggle_dir *= -1
                        stuck_count = 0
                else:
                    stuck_count = 0
                last_pos = pos
            else:
                print(f"  [ID {sid}] Failed to read position (possibly resetting)...")
                stuck_count = 5 # Force resend next successful read
                
        print(f"  -> Timeout reached for SC Servo {sid}! Did not reach {target}.")
        return False

    def robust_move_sc_pair(self, sid2, target2, sid3, target3, speed, timeout=15.0, check_target3=None, check_dir3='>='):
        print(f"[SERVO] Moving Servo {sid2} to {target2} and Servo {sid3} to {target3} together...")
        start_time = time.time()
        reached2 = False
        reached3 = False
        
        last_pos2 = -1
        last_pos3 = -1
        start_pos2 = None
        start_pos3 = None
        stuck_count2 = 0
        stuck_count3 = 0
        wiggle_dir2 = 1
        wiggle_dir3 = 1
        
        # Send initial commands
        with self._io_lock:
            self._write1(sid2, SCSCL_TORQUE_ENABLE, 1, "enable torque")
            self.scsHandler.WritePos(sid2, target2, 0, speed)
            self._write1(sid3, SCSCL_TORQUE_ENABLE, 1, "enable torque")
            self.scsHandler.WritePos(sid3, target3, 0, speed)
            
        while time.time() - start_time < timeout:
            time.sleep(0.3)
            
            if not reached2:
                with self._io_lock:
                    pos2, res2, error2 = self.scsHandler.ReadPos(sid2)
                if res2 == COMM_SUCCESS:
                    if start_pos2 is None:
                        start_pos2 = pos2
                    print(f"  [ID {sid2}] Current Pos: {pos2} | Target: {target2} (Start: {start_pos2})")
                    
                    is_reached2 = False
                    if start_pos2 is not None:
                        if target2 < start_pos2:
                            is_reached2 = (pos2 <= target2 + 15)
                        else:
                            is_reached2 = (pos2 >= target2 - 15)
                    else:
                        is_reached2 = (abs(pos2 - target2) <= 15)
                        
                    if is_reached2:
                        print(f"  -> Servo {sid2} reached target!")
                        reached2 = True
                    else:
                        if abs(pos2 - last_pos2) < 3:
                            stuck_count2 += 1
                            if stuck_count2 >= 3:
                                wiggle_target = self._clamp_wiggle(sid2, target2, wiggle_dir2)
                                print(f"  [ID {sid2}] JAM DETECTED! Jiggling target to {wiggle_target} to build momentum...")
                                with self._io_lock:
                                    self._write1(sid2, SCSCL_TORQUE_ENABLE, 1, "enable torque")
                                    self.scsHandler.WritePos(sid2, int(wiggle_target), 0, speed)
                                wiggle_dir2 *= -1
                                stuck_count2 = 0
                        else:
                            stuck_count2 = 0
                    last_pos2 = pos2
                else:
                    print(f"  [ID {sid2}] Read failed (possibly resetting)...")
                    stuck_count2 = 5
                    
            if not reached3:
                with self._io_lock:
                    pos3, res3, error3 = self.scsHandler.ReadPos(sid3)
                if res3 == COMM_SUCCESS:
                    if start_pos3 is None:
                        start_pos3 = pos3
                    if check_target3 is not None:
                        print(f"  [ID {sid3}] Current Pos: {pos3} | Target: {target3} (Checking {check_dir3} {check_target3})")
                        if check_dir3 == '>=' and pos3 >= check_target3:
                            print(f"  -> Servo {sid3} crossed threshold {check_target3}!")
                            reached3 = True
                        elif check_dir3 == '<=' and pos3 <= check_target3:
                            print(f"  -> Servo {sid3} crossed threshold {check_target3}!")
                            reached3 = True
                    else:
                        print(f"  [ID {sid3}] Current Pos: {pos3} | Target: {target3} (Start: {start_pos3})")
                        is_reached3 = False
                        if start_pos3 is not None:
                            if target3 < start_pos3:
                                is_reached3 = (pos3 <= target3 + 20)
                            else:
                                is_reached3 = (pos3 >= target3 - 20)
                        else:
                            is_reached3 = (abs(pos3 - target3) <= 20)
                            
                        if is_reached3:
                            print(f"  -> Servo {sid3} reached target!")
                            reached3 = True
                            
                    if not reached3:
                        if abs(pos3 - last_pos3) < 3:
                            stuck_count3 += 1
                            if stuck_count3 >= 3:
                                wiggle_target = self._clamp_wiggle(sid3, target3, wiggle_dir3)
                                print(f"  [ID {sid3}] JAM DETECTED! Jiggling target to {wiggle_target} to build momentum...")
                                with self._io_lock:
                                    self._write1(sid3, SCSCL_TORQUE_ENABLE, 1, "enable torque")
                                    self.scsHandler.WritePos(sid3, int(wiggle_target), 0, speed)
                                wiggle_dir3 *= -1
                                stuck_count3 = 0
                        else:
                            stuck_count3 = 0
                    last_pos3 = pos3
                else:
                    print(f"  [ID {sid3}] Read failed (possibly resetting)...")
                    stuck_count3 = 5
                    
            if reached2 and reached3:
                return True
                
        print(f"  -> Timeout reached for SC servos! Did not fully complete.")
        return False

    def move_dual_lid_sync(self, target1, target2, speed=DEFAULT_LID_SPEED, acc=DEFAULT_LID_ACC, tolerance=DEFAULT_LID_TOLERANCE, threshold=None, on_threshold_cb=None, label="DUAL LID MOTION"):
        """
        Synchronously moves Servo 1 and Servo 2 simultaneously using SyncWrite (or RegWrite+Action fallback).
        Monitors both encoders in real time until both servos reach their targets within tolerance threshold.
        If threshold and on_threshold_cb are provided, calls on_threshold_cb as soon as both servos are within threshold distance of target, while servos continue moving all the way to target without stopping.
        """
        target1 = int(target1)
        target2 = int(target2)
        speed = int(speed)
        acc = int(acc)
        tolerance = int(tolerance)

        print(f"\n[SERVO] === {label}: SERVO 1 -> {target1} | SERVO 2 -> {target2} (SPEED: {speed}, TOL: ±{tolerance}) ===")

        with self._io_lock:
            self._write1(1, STS_MODE, 0, "set position mode")
            self._write1(2, STS_MODE, 0, "set position mode")
            self._write1(1, STS_TORQUE_ENABLE, 1, "enable torque")
            self._write1(2, STS_TORQUE_ENABLE, 1, "enable torque")

            pos1_start, r1, _ = self.stsHandler.ReadPos(1)
            pos2_start, r2, _ = self.stsHandler.ReadPos(2)
            p1_str = f"{pos1_start}" if r1 == COMM_SUCCESS else "ERR"
            p2_str = f"{pos2_start}" if r2 == COMM_SUCCESS else "ERR"
            print(f"[SERVO] Starting Positions -> Servo 1: {p1_str} | Servo 2: {p2_str}")

            self.stsHandler.SyncWritePosEx(1, target1, speed, acc)
            self.stsHandler.SyncWritePosEx(2, target2, speed, acc)
            res_sync = self.stsHandler.groupSyncWrite.txPacket()
            self.stsHandler.groupSyncWrite.clearParam()

            if res_sync != COMM_SUCCESS:
                self.stsHandler.RegWritePosEx(1, target1, speed, acc)
                self.stsHandler.RegWritePosEx(2, target2, speed, acc)
                self.stsHandler.RegAction()

        start_t = time.time()
        max_wait = 12.0
        last_p1 = pos1_start if r1 == COMM_SUCCESS else 0
        last_p2 = pos2_start if r2 == COMM_SUCCESS else 0
        stall_count = 0
        threshold_fired = False
        reached = False

        while time.time() - start_t < max_wait:
            if check_emergency_stop():
                print("\n[SERVO EMERGENCY STOP] Halting both servos immediately!")
                with self._io_lock:
                    self._write1(1, STS_TORQUE_ENABLE, 0, "disable torque")
                    self._write1(2, STS_TORQUE_ENABLE, 0, "disable torque")
                return False

            time.sleep(0.04)
            with self._io_lock:
                pos1_now, r1, _ = self.stsHandler.ReadPos(1)
                pos2_now, r2, _ = self.stsHandler.ReadPos(2)

            dist1 = abs(pos1_now - target1) if r1 == COMM_SUCCESS else 9999
            dist2 = abs(pos2_now - target2) if r2 == COMM_SUCCESS else 9999

            # Threshold trigger: Trigger latches when lid reaches threshold, while lid continues moving to target!
            if on_threshold_cb and not threshold_fired:
                if threshold is not None and (dist1 <= threshold and dist2 <= threshold):
                    threshold_fired = True
                    print(f"\n[SERVO] [THRESHOLD TRIGGER] ID 1 dist={dist1}, ID 2 dist={dist2} <= {threshold}! Firing latch trigger...")
                    try:
                        on_threshold_cb()
                    except Exception as cb_err:
                        print(f"[SERVO] Error in on_threshold_cb: {cb_err}")

            p1_done = (r1 == COMM_SUCCESS and dist1 <= tolerance)
            p2_done = (r2 == COMM_SUCCESS and dist2 <= tolerance)

            if p1_done and p2_done:
                reached = True
                break

            # Mechanical seated lid / resistance check near target
            if r1 == COMM_SUCCESS and r2 == COMM_SUCCESS:
                if abs(pos1_now - last_p1) < 4 and abs(pos2_now - last_p2) < 4:
                    stall_count += 1
                    if stall_count >= 10 and dist1 <= (tolerance + 50) and dist2 <= (tolerance + 50):
                        print(f"\n[SERVO] [LID SEATED] Mechanical limit reached (ID 1: {pos1_now}, ID 2: {pos2_now}). Holding target position...")
                        reached = True
                        break
                else:
                    stall_count = 0
                last_p1 = pos1_now
                last_p2 = pos2_now

        # Crucial: Ensure torque remains firmly ENABLED on both servos to hold position
        with self._io_lock:
            self._write1(1, STS_TORQUE_ENABLE, 1, "ensure holding torque")
            self._write1(2, STS_TORQUE_ENABLE, 1, "ensure holding torque")
            pos1_fin, _, _ = self.stsHandler.ReadPos(1)
            pos2_fin, _, _ = self.stsHandler.ReadPos(2)

        print(f"[SERVO] [SYNC REACHED] Final Positions: Servo 1 = {pos1_fin} (Target: {target1}) | Servo 2 = {pos2_fin} (Target: {target2}) [TORQUE HELD]")

        if on_threshold_cb and not threshold_fired:
            threshold_fired = True
            try:
                on_threshold_cb()
            except Exception as cb_err:
                print(f"[SERVO] Error in fallback on_threshold_cb: {cb_err}")

        if not reached:
            print(f"[SERVO] [WARNING] {label}: lid did not reach target within {max_wait:.0f}s.")
        return reached

    def move_latches(self, target3, target4, speed=DEFAULT_LATCH_SPEED, timeout=5.0):
        """
        Moves SC09 latch servos (ID 3 & ID 4) simultaneously with FULL TORQUE and anti-jam protection.
        """
        target3 = int(target3)
        target4 = int(target4)
        speed = int(speed)

        print(f"[SERVO] Moving Latches -> Servo 3: {target3} | Servo 4: {target4} (Speed: {speed}) with FULL TORQUE")

        with self._io_lock:
            self.scsHandler.write1ByteTxRx(3, SCSCL_TORQUE_ENABLE, 1)
            self.scsHandler.WritePos(3, target3, 0, speed)
            self.scsHandler.write1ByteTxRx(4, SCSCL_TORQUE_ENABLE, 1)
            self.scsHandler.WritePos(4, target4, 0, speed)

        start_t = time.time()
        last_pos3 = -1
        last_pos4 = -1
        stuck_count3 = 0
        stuck_count4 = 0
        p3_ok = False
        p4_ok = False

        while time.time() - start_t < timeout:
            if check_emergency_stop():
                print("\n[SERVO EMERGENCY STOP] Halting latches!")
                return False

            time.sleep(0.08)
            with self._io_lock:
                pos3, r3, _ = self.scsHandler.ReadPos(3)
                pos4, r4, _ = self.scsHandler.ReadPos(4)

            if r3 == COMM_SUCCESS:
                p3_ok = (abs(pos3 - target3) <= 25)
                if not p3_ok:
                    if abs(pos3 - last_pos3) < 3:
                        stuck_count3 += 1
                        if stuck_count3 >= 3:
                            with self._io_lock:
                                self.scsHandler.write1ByteTxRx(3, SCSCL_TORQUE_ENABLE, 1)
                                self.scsHandler.WritePos(3, target3, 0, speed)
                            stuck_count3 = 0
                    else:
                        stuck_count3 = 0
                last_pos3 = pos3

            if r4 == COMM_SUCCESS:
                p4_ok = (abs(pos4 - target4) <= 25)
                if not p4_ok:
                    if abs(pos4 - last_pos4) < 3:
                        stuck_count4 += 1
                        if stuck_count4 >= 3:
                            with self._io_lock:
                                self.scsHandler.write1ByteTxRx(4, SCSCL_TORQUE_ENABLE, 1)
                                self.scsHandler.WritePos(4, target4, 0, speed)
                            stuck_count4 = 0
                    else:
                        stuck_count4 = 0
                last_pos4 = pos4

            if p3_ok and p4_ok:
                break

        with self._io_lock:
            p3_fin, _, _ = self.scsHandler.ReadPos(3)
            p4_fin, _, _ = self.scsHandler.ReadPos(4)
        print(f"[SERVO] Latches Final -> Servo 3: {p3_fin} (Target {target3}, ok={p3_ok}) | Servo 4: {p4_fin} (Target {target4}, ok={p4_ok})")
        return p3_ok and p4_ok

    def perform_locking(self, force=False):
        """
        Execute 4-servo locking sequence:
        Step 1: Move Dual Lid DOWN synchronously (Servo 1 & Servo 2).
                When Servo 1 & 2 reach the threshold near target, trigger Latches (Servo 3 & 4) to lock.
                Servo 1 & 2 continue all the way to their target and hold torque (never stopped or disabled).
        Step 2: Ensure Latches (Servo 3 & 4) reach lock target with full torque.
        Returns True only when the latches confirm the lock position.
        """
        if not self._sequence_lock.acquire(timeout=30.0):
            print("[SERVO] [ERROR] Lock request dropped: another sequence is still running after 30s.")
            return False
        self.sequence_active = True
        try:
            print("\n--- STARTING 4-SERVO LOCKING SEQUENCE ---")
            cfg = self.load_sequence_config()["lock"]
            st1_pos = cfg.get("st1_pos", DEFAULT_LID1_LOCK_POS)
            st2_pos = cfg.get("st2_pos", DEFAULT_LID2_LOCK_POS)
            st_spd = cfg.get("st_speed", DEFAULT_LID_SPEED)
            st_acc = cfg.get("st_acc", DEFAULT_LID_ACC)
            st_tol = cfg.get("st_tol", DEFAULT_LID_TOLERANCE)
            st_threshold = cfg.get("st_threshold", DEFAULT_LID_THRESHOLD)
            sc3_pos = cfg.get("sc3_pos", DEFAULT_LATCH3_LOCK_POS)
            sc4_pos = cfg.get("sc4_pos", DEFAULT_LATCH4_LOCK_POS)
            sc_spd = cfg.get("sc_speed", DEFAULT_LATCH_SPEED)

            if not force and self.last_state == 'lock':
                print("[SERVO SAFETY] Mechanism is ALREADY LOCKED (last_state='lock'). Re-verifying latches...")
                if self.move_latches(sc3_pos, sc4_pos, sc_spd, timeout=2.0):
                    return True
                print("[SERVO SAFETY] Latches not at lock position: running the full lock sequence.")

            # Step 1: Move Dual Lid DOWN synchronously towards st1_pos & st2_pos with full torque
            print(f"\nStep 1: Dual Lid DOWN -> ID 1: {st1_pos} & ID 2: {st2_pos} (Speed: {st_spd}, Tol: ±{st_tol})")
            lid_ok = self.move_dual_lid_sync(
                st1_pos, st2_pos,
                speed=st_spd, acc=st_acc, tolerance=st_tol,
                label="LOCK: DUAL LID DOWN"
            )
            time.sleep(0.3)

            # Step 2: Engage Latches (Servo 3 & 4) with FULL TORQUE (Sequential - prevents half-duplex UART bus collisions)
            print(f"\nStep 2: Engaging Latches with FULL TORQUE -> ID 3: {sc3_pos} & ID 4: {sc4_pos} (Speed: {sc_spd})")
            latches_ok = self.move_latches(sc3_pos, sc4_pos, speed=sc_spd, timeout=5.0)
            if not latches_ok:
                print("[SERVO WARNING] Latches did not confirm lock. Retrying once...")
                time.sleep(0.2)
                latches_ok = self.move_latches(sc3_pos, sc4_pos, speed=sc_spd, timeout=3.0)

            if not (lid_ok and latches_ok):
                # Do not record 'lock': the next request must run the full sequence again.
                print(f"[SERVO] [ERROR] LOCK NOT CONFIRMED (lid_ok={lid_ok}, latches_ok={latches_ok}). Payload may be unsecured!")
                self.last_state = 'unknown'
                return False

            print("\nLocking sequence complete! All servos reached target with torque held.")
            self.last_state = 'lock'
            self._save_state('lock')
            return True
        except Exception as e:
            print(f"[SERVO] Locking sequence failed: {e}")
            traceback.print_exc()
            self.last_state = 'unknown'
            return False
        finally:
            self.sequence_active = False
            self._sequence_lock.release()

    def perform_unlocking(self, force=False):
        """
        Execute 4-servo unlocking sequence:
        Step 1: Retract Latches (Servo 3 & Servo 4) with FULL TORQUE completely out to unlock targets.
        Step 2: ONLY AFTER latches are fully retracted, Move Dual Lid (Servo 1 & Servo 2) to unlock target.
        Returns True only when both steps confirm their targets.
        """
        if not self._sequence_lock.acquire(timeout=30.0):
            print("[SERVO] [ERROR] Unlock request dropped: another sequence is still running after 30s.")
            return False
        self.sequence_active = True
        try:
            print("\n--- STARTING 4-SERVO UNLOCKING SEQUENCE ---")
            cfg = self.load_sequence_config()["unlock"]
            st1_pos = cfg.get("st1_pos", DEFAULT_LID1_UNLOCK_POS)
            st2_pos = cfg.get("st2_pos", DEFAULT_LID2_UNLOCK_POS)
            st_spd = cfg.get("st_speed", DEFAULT_LID_SPEED)
            st_acc = cfg.get("st_acc", DEFAULT_LID_ACC)
            st_tol = cfg.get("st_tol", DEFAULT_LID_TOLERANCE)
            sc3_pos = cfg.get("sc3_pos", DEFAULT_LATCH3_UNLOCK_POS)
            sc4_pos = cfg.get("sc4_pos", DEFAULT_LATCH4_UNLOCK_POS)
            sc_spd = cfg.get("sc_speed", DEFAULT_LATCH_SPEED)

            if not force and self.last_state == 'unlock':
                print("[SERVO SAFETY] Mechanism is ALREADY UNLOCKED (last_state='unlock'). Skipping redundant unlock moves.")
                return True

            # Step 1: Retract Latches (SC servos 3 & 4) with FULL TORQUE
            print(f"\nStep 1: Retracting Latches with FULL TORQUE -> ID 3: {sc3_pos} & ID 4: {sc4_pos} (Speed: {sc_spd})")
            latches_ok = self.move_latches(sc3_pos, sc4_pos, speed=sc_spd, timeout=5.0)
            if not latches_ok:
                print("[SERVO WARNING] Latches taking longer or under resistance. Re-verifying full torque unlock position...")
                time.sleep(0.2)
                latches_ok = self.move_latches(sc3_pos, sc4_pos, speed=sc_spd, timeout=3.0)
            if not latches_ok:
                # Lifting the lid against latches that are still engaged would strain the
                # mechanism and leave the state unknown, so stop here.
                print("[SERVO] [ERROR] Latches did not retract. Lid NOT moved; unlock aborted.")
                self.last_state = 'unknown'
                return False

            time.sleep(0.3)

            # Step 2: Now that latches are safely out, move Dual Lid to UNLOCK targets
            print(f"\nStep 2: Moving Dual Lid to UNLOCK -> ID 1: {st1_pos} & ID 2: {st2_pos} (Speed: {st_spd}, Tol: ±{st_tol})")
            lid_ok = self.move_dual_lid_sync(st1_pos, st2_pos, speed=st_spd, acc=st_acc, tolerance=st_tol, label="UNLOCK: DUAL LID UP")
            time.sleep(0.3)
            if not lid_ok:
                print("[SERVO] [ERROR] Lid did not reach the unlock position.")
                self.last_state = 'unknown'
                return False

            print("\nUnlocking sequence complete! All servos at unlock target.")
            self.last_state = 'unlock'
            self._save_state('unlock')
            return True
        except Exception as e:
            print(f"[SERVO] Unlocking sequence failed: {e}")
            traceback.print_exc()
            self.last_state = 'unknown'
            return False
        finally:
            self.sequence_active = False
            self._sequence_lock.release()

    def start_monitoring(self):
        if self._running:
            return
        self._running = True
        self._thread = threading.Thread(target=self._monitor_loop, daemon=True, name="ServoMonitor")
        self._thread.start()
        print("[SERVO] Servo Output channel monitoring started.")

    def stop_monitoring(self):
        self._running = False
        if self._thread:
            self._thread.join(timeout=1.0)

    def _monitor_loop(self):
        """Monitor loop - UNLOCK when PWM > 1500 (HIGH), LOCK when PWM <= 1500 (LOW)."""
        print("[SERVO] Monitor loop started successfully.")
        while self._running:
            try:
                # Reopen the servo bus if its USB adapter dropped out and came back.
                self.check_port_and_reconnect()

                # If drone autonomy is paused for manual WebTool testing, skip MAVLink triggers
                if not getattr(self, "drone_mode_enabled", True):
                    time.sleep(0.2)
                    continue

                # Periodically request the stream if we haven't received a MAVLink update recently
                current_time = time.time()
                if (current_time - self.last_trigger_rx_time > 3.0) and (current_time - self.last_stream_request_time > 5.0):
                    self.request_servo_output_raw_stream()
                    self.last_stream_request_time = current_time

                # Read target state from the payload trigger output (SERVO_OUTPUT_RAW).
                # Ignore stale values: a value older than 3 s may not reflect the FC any more.
                ch_pwm = self.trigger_raw if (current_time - self.last_trigger_rx_time) <= 3.0 else 0

                if ch_pwm > 0:
                    # HIGH (> 1500) = UNLOCK, LOW (<= 1500) = LOCK
                    target_state = 'unlock' if ch_pwm > 1500 else 'lock'
                    
                    if target_state != self.last_triggered_state and not self.sequence_active:
                        self.last_triggered_state = target_state
                        if target_state == 'unlock':
                            print(f"[SERVO] Triggering UNLOCK sequence (SERVO{self.trigger_channel} PWM: {ch_pwm} - HIGH)")
                            threading.Thread(target=self.perform_unlocking, daemon=True, name="UnlockSequenceThread").start()
                        else:
                            print(f"[SERVO] Triggering LOCK sequence (SERVO{self.trigger_channel} PWM: {ch_pwm} - LOW)")
                            threading.Thread(target=self.perform_locking, daemon=True, name="LockSequenceThread").start()
                

            except Exception as e:
                print(f"[SERVO] Monitor loop error: {e}")
                traceback.print_exc()
            
            time.sleep(0.1) # 10Hz monitoring
