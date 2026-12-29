# Flight-controller log cache HTTP service: list/download DataFlash logs over the existing
# DroneKit MAVLink link using QGC-style LOG_REQUEST_LIST / LOG_REQUEST_DATA chunks.
# No MAVFTP — avoids FILE_TRANSFER_PROTOCOL contention on UART telemetry.

import json
import os
import re
import socket
import threading
import time
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, quote, unquote, urlparse
import mimetypes
import queue
from pymavlink import mavutil
from scripts.mavftp import MAVFTP, MAVFTPSettings, FtpError

class FTPMasterWrapper:
    def __init__(self, real_master):
        self.real_master = real_master
        self.msg_queue = queue.Queue()
        self.source_system = real_master.source_system
        self.source_component = real_master.source_component
        self.target_system = real_master.target_system
        self.target_component = real_master.target_component
        self.mav = real_master.mav

    def recv_match(self, type=None, blocking=False, timeout=0):
        try:
            return self.msg_queue.get(block=blocking, timeout=timeout)
        except queue.Empty:
            return None



def flight_recordings_dir():
    """Folder holding the armed-flight videos (<DDMMYYYY>/<drone>_<HHMMSS>.mp4). main.py records here."""
    videos_dir = os.path.expanduser(os.environ.get("PL_VIDEOS_DIR", "~/Videos"))
    return os.path.join(videos_dir, "Precision-Land")


def parse_byte_range(header, size):
    """Parse a single 'bytes=a-b' Range header into (start, end) inclusive.

    None = no usable range (send the whole file). ValueError = range outside the file (416).
    """
    match = re.fullmatch(r"bytes=(\d*)-(\d*)", (header or "").strip())
    if not match or match.groups() == ("", ""):
        return None
    first, last = match.groups()
    if first == "":
        length = int(last)
        if length == 0 or size == 0:
            raise ValueError("range not satisfiable")
        return max(0, size - length), size - 1
    start = int(first)
    end = min(int(last), size - 1) if last else size - 1
    if last and int(last) < start:
        return None
    if start >= size:
        raise ValueError("range not satisfiable")
    return start, end


class FlightControllerLogService:
    # QGroundControl downloads DataFlash logs in 512 LOG_DATA bins per chunk.
    LOG_DATA_LEN = 90
    QGC_CHUNK_BINS = int(os.environ.get("JECH_FC_LOG_QGC_CHUNK_BINS", "512"))  # 512 bins (46KB) matches QGroundControl standard block
    QGC_CHUNK_SIZE = LOG_DATA_LEN * QGC_CHUNK_BINS
    QGC_DATA_TIMEOUT_SEC = float(os.environ.get("JECH_FC_LOG_QGC_RETRY_SEC", "0.2"))  # 200ms silence timeout for low-latency Ethernet RTT
    LOG_DOWNLOAD_WALL_TIMEOUT_SEC = float(os.environ.get("JECH_FC_LOG_DOWNLOAD_TIMEOUT_SEC", "7200"))
    VIDEO_EXTENSIONS = {".mp4", ".avi"}
    VIDEO_CHUNK_SIZE = 256 * 1024
    PAUSE_TELEMETRY_DURING_DOWNLOAD = os.environ.get("JECH_FC_LOG_PAUSE_TELEMETRY", "1") != "0"

    def __init__(self, vehicle, cache_dir, web_root, host="0.0.0.0", port=8765, public_host=None):
        self.vehicle = vehicle
        self.cache_dir = Path(cache_dir)
        self.cache_dir.mkdir(parents=True, exist_ok=True)
        self.web_root = Path(web_root)
        self.recordings_dir = Path(flight_recordings_dir())
        self.host = host
        # Hostname/address to display in log messages (bind host may be resolved IP).
        self.public_host = public_host or host
        self.port = port

        self._download_lock = threading.RLock()
        self._list_lock = threading.Lock()
        self._list_entries = {}
        self._list_event = threading.Event()
        self._http_thread = None
        self._auto_download_in_progress = False
        self._client_activity_lock = threading.Lock()
        self._flight_log_download_active = False
        self._flight_log_download_started_mono = 0.0
        self._flight_log_download_label = ""
        self._auto_download_status_msg = ""
        self._param_cache = {}
        self._param_cache_loaded_at = 0.0
        self._param_value_waiters = {}
        self._param_value_lock = threading.Lock()

        # Live battery telemetry (for LogFinder header).
        self._battery_lock = threading.Lock()
        self._battery_status = {
            "updated_mono": 0.0,
            "voltage_v": None,
            "current_a": None,
            "temperature_c": None,
        }

        # Streaming download state (QGC-style chunk table).
        self._stream_cv = threading.Condition(threading.RLock())
        self._stream_state = None

        self.ftp_master = FTPMasterWrapper(self.vehicle._master)
        
        # Link to external ServoController to allow live web config updates
        self.servo_controller = None

        self.vehicle.add_message_listener("LOG_ENTRY", self._on_log_entry)
        self.vehicle.add_message_listener("LOG_DATA", self._on_log_data)
        self.vehicle.add_message_listener("FILE_TRANSFER_PROTOCOL", self._on_ftp)
        self.vehicle.add_message_listener("PARAM_VALUE", self._on_param_value)
        self.vehicle.add_message_listener("SYS_STATUS", self._on_sys_status)
        self.vehicle.add_message_listener("BATTERY_STATUS", self._on_battery_status)

    @property
    def servo_config_path(self):
        return self.web_root.parent / "servo-config.json"

    def _battery_update(self, **kwargs):
        with self._battery_lock:
            self._battery_status["updated_mono"] = time.monotonic()
            for k, v in kwargs.items():
                if v is not None:
                    self._battery_status[k] = v

    def _on_sys_status(self, vehicle, name, message):
        # SYS_STATUS provides voltage_battery (mV) and current_battery (cA) for the main battery.
        try:
            voltage_mv = int(getattr(message, "voltage_battery", -1))
            current_ca = int(getattr(message, "current_battery", -1))
            voltage_v = (voltage_mv / 1000.0) if voltage_mv > 0 else None
            current_a = (current_ca / 100.0) if current_ca >= 0 else None
            self._battery_update(voltage_v=voltage_v, current_a=current_a)
        except Exception:
            return

    def _on_battery_status(self, vehicle, name, message):
        # BATTERY_STATUS temperature is in centi-degC; may be 32767 if unknown.
        try:
            temp_cdeg = int(getattr(message, "temperature", 32767))
            temperature_c = None
            if temp_cdeg != 32767:
                temperature_c = temp_cdeg / 100.0
            self._battery_update(temperature_c=temperature_c)
        except Exception:
            return

    def battery_public_status(self):
        with self._battery_lock:
            st = dict(self._battery_status)
        age = time.monotonic() - float(st.get("updated_mono") or 0.0)
        return {
            "ok": age < 5.0,
            "age_sec": round(age, 2),
            "voltage_v": st.get("voltage_v"),
            "current_a": st.get("current_a"),
            "temperature_c": st.get("temperature_c"),
        }

    def _on_ftp(self, vehicle, name, message):
        self.ftp_master.msg_queue.put(message)

    def _on_param_value(self, vehicle, name, message):
        raw_id = getattr(message, "param_id", "")
        if isinstance(raw_id, bytes):
            param_id = raw_id.decode("ascii", errors="ignore")
        else:
            param_id = str(raw_id)
        param_id = param_id.rstrip("\x00")
        value = float(getattr(message, "param_value", 0.0))
        ptype = int(getattr(message, "param_type", 0))
        with self._param_value_lock:
            waiter = self._param_value_waiters.get(param_id)
            if waiter is not None:
                waiter["value"] = value
                waiter["type"] = ptype
                waiter["event"].set()

    def _set_auto_download_msg(self, msg: str) -> None:
        with self._client_activity_lock:
            self._auto_download_status_msg = msg

    def _flight_log_download_enter(self, label: str) -> None:
        with self._client_activity_lock:
            self._flight_log_download_active = True
            self._flight_log_download_label = label
            self._flight_log_download_started_mono = time.monotonic()

    def _flight_log_download_leave(self) -> None:
        with self._client_activity_lock:
            self._flight_log_download_active = False
            self._flight_log_download_label = ""
            self._flight_log_download_started_mono = 0.0

    def log_download_public_status(self):
        """Snapshot for Log Finder (GET /api/log-download-status): bytes received vs expected, elapsed time."""
        with self._stream_cv:
            st = self._stream_state
            bytes_downloaded = int(st.get("bytes_written", 0)) if st else 0
            expected_bytes = int(st.get("expected_size", 0)) if st else 0
            log_id = st.get("log_id") if st else None
            current_kbps = round(float(st.get("current_rate_bps", 0.0)) / 1024.0, 1) if st else 0.0
            average_kbps = round(float(st.get("average_rate_bps", 0.0)) / 1024.0, 1) if st else 0.0
            packet_rate = round(float(st.get("packet_rate", 0.0)), 1) if st else 0.0
            missing_bins = int(st.get("missing_bins", 0)) if st else 0
            retries = int(st.get("retries", 0)) if st else 0
            transfer_method = st.get("transfer_method") if st else ""
        with self._client_activity_lock:
            auto_wait = self._auto_download_in_progress and not self._flight_log_download_active
            busy = self._flight_log_download_active or auto_wait
            elapsed = 0.0
            if self._flight_log_download_active and self._flight_log_download_started_mono > 0:
                elapsed = time.monotonic() - self._flight_log_download_started_mono
            bits = []
            if auto_wait:
                bits.append(self._auto_download_status_msg or "Auto log download (waiting)")
            if self._flight_log_download_active:
                bits.append(self._flight_log_download_label or "MAVFTP log transfer")
            detail = " — ".join(bits) if bits else ""
        return {
            "busy": busy,
            "detail": detail,
            "elapsed_sec": round(elapsed, 1) if busy else 0.0,
            "auto_download_pending": auto_wait,
            "bytes_downloaded": bytes_downloaded,
            "expected_bytes": expected_bytes,
            "log_id": log_id,
            "current_kbps": current_kbps,
            "average_kbps": average_kbps,
            "packet_rate": packet_rate,
            "missing_bins": missing_bins,
            "retries": retries,
            "transfer_method": transfer_method,
        }

    def cancel_download(self):
        """Immediately halts any in-progress log download (QGC or MAVFTP) and resets flight controller stream."""
        with self._stream_cv:
            if self._stream_state:
                self._stream_state["cancelled"] = True
                self._stream_cv.notify_all()
                try:
                    self._send_log_request_end()
                except Exception:
                    pass
                print("[LOG SERVICE] Download cancellation signal issued by operator.")
                return {"ok": True, "message": "Log download cancelled"}
        return {"ok": False, "message": "No active log download to cancel"}

    def default_servo_config(self):
        return {
            "st3215": {"min": 0, "max": 4095, "home": 0},
            "sc09_2": {"min": 0, "max": 1023},
            "sc09_3": {"min": 0, "max": 1023},
        }

    def load_servo_config(self):
        cfg_path = self.servo_config_path
        if cfg_path.exists():
            with open(cfg_path, "r", encoding="utf-8") as f:
                loaded = json.load(f)
        else:
            loaded = {}
        config = self.default_servo_config()
        for key, value in loaded.items():
            if key in config and isinstance(value, dict):
                config[key].update(value)
        return config

    def save_servo_config(self, config):
        cfg_path = self.servo_config_path
        with open(cfg_path, "w", encoding="utf-8") as f:
            json.dump(config, f, indent=4)

    def apply_servo_config(self, config):
        if not self.servo_controller:
            return {"ok": False, "error": "Servo controller is not connected"}
        st = config.get("st3215", {})
        sc09_configs = {
            2: config.get("sc09_2", {"min": 0, "max": 1023}),
            3: config.get("sc09_3", {"min": 0, "max": 1023}),
        }
        self.servo_controller.initialize_servos(st_config=st, sc09_configs=sc09_configs)
        return {"ok": True, "config": self.servo_controller.get_config()}

    def ensure_servo_controller(self, port=None):
        if self.servo_controller is not None and self.servo_controller.connected:
            return self.servo_controller
        try:
            from servo_controller import ServoController
            print("[SERVO] Initializing ServoController on demand...")
            self.servo_controller = ServoController(
                vehicle=self.vehicle,
                port_name=port,
                baudrate=1000000
            )
            self.servo_controller.initialize_servos()
            self.servo_controller.start_monitoring()
            return self.servo_controller
        except Exception as e:
            print(f"[SERVO] Failed to initialize servo controller on demand: {e}")
            return None

    def servo_status(self, sid=None):
        if not self.servo_controller:
            self.ensure_servo_controller()
        if not self.servo_controller:
            return {
                "ok": False,
                "connected": False,
                "error": "Servo controller is not initialized or port not connected",
                "drone_mode_active": False,
                "config": self.load_servo_config()
            }
        status = self.servo_controller.read_status(sid=sid)
        status["connected"] = self.servo_controller.connected
        status["port"] = getattr(self.servo_controller, "port_name", "Unknown")
        status["drone_mode_active"] = getattr(self.servo_controller, "drone_mode_enabled", True)
        status["sequence_active"] = getattr(self.servo_controller, "sequence_active", False)
        status["last_state"] = getattr(self.servo_controller, "last_state", "unknown")
        status["physical_state"] = self.servo_controller.detect_physical_state()
        status["sequence_config"] = self.servo_controller.load_sequence_config()
        return status

    def servo_action(self, body):
        action = str(body.get("action", "")).strip().lower()

        if action == "connect":
            port = body.get("port")
            ctrl = self.ensure_servo_controller(port=port)
            if not ctrl or not ctrl.connected:
                return {"ok": False, "error": "Failed to connect to servo serial bus"}
            return {"ok": True, "message": "Connected to servo controller", "status": self.servo_status()}

        if not self.servo_controller:
            self.ensure_servo_controller()
        if not self.servo_controller:
            return {"ok": False, "error": "Servo controller is not connected"}

        sid = body.get("id", body.get("sid", "all"))

        # Drone autonomy mode pause/resume
        if action == "pause_drone_mode":
            return self.servo_controller.pause_drone_mode()
        if action == "resume_drone_mode":
            return self.servo_controller.resume_drone_mode()

        # Full Sequences
        if action == "lock_sequence":
            threading.Thread(target=self.servo_controller.perform_locking, kwargs={"force": True}, daemon=True, name="WebLockSeq").start()
            return {"ok": True, "message": "Lock sequence started in background"}
        if action == "unlock_sequence":
            threading.Thread(target=self.servo_controller.perform_unlocking, kwargs={"force": True}, daemon=True, name="WebUnlockSeq").start()
            return {"ok": True, "message": "Unlock sequence started in background"}

        # Subsystem Sync Movement
        if action == "move_lids":
            target1 = int(body.get("target1", 2048))
            target2 = int(body.get("target2", 2048))
            speed = body.get("speed")
            acc = int(body.get("acc", 50))
            tol = int(body.get("tolerance", 70))
            threading.Thread(
                target=self.servo_controller.move_dual_lid_sync,
                args=(target1, target2),
                kwargs={"speed": int(speed) if speed else 2400, "acc": acc, "tolerance": tol, "label": "WEB DUAL LID"},
                daemon=True,
                name="WebDualLid"
            ).start()
            return {"ok": True, "message": f"Moving Dual Lids: ID 1 -> {target1}, ID 2 -> {target2}"}

        if action == "move_latches":
            target3 = int(body.get("target3", 520))
            target4 = int(body.get("target4", 700))
            speed = body.get("speed")
            threading.Thread(
                target=self.servo_controller.move_latches,
                args=(target3, target4),
                kwargs={"speed": int(speed) if speed else 1500},
                daemon=True,
                name="WebLatches"
            ).start()
            return {"ok": True, "message": f"Moving Latches: ID 3 -> {target3}, ID 4 -> {target4}"}

        # Fine-Tuning & Jogging
        if action == "jog":
            if sid in (None, "all"):
                raise ValueError("jog requires a specific servo id")
            delta = int(body.get("delta", 50))
            speed = body.get("speed")
            return self.servo_controller.jog(sid, delta, speed=speed)

        # Torque & Hand Positioning
        if action == "relax_all":
            return self.servo_controller.relax_all()
        if action == "hold_all":
            return self.servo_controller.hold_all()

        # Teach-In & Calibration
        if action == "capture_live":
            seq = body.get("sequence", "lock")
            return self.servo_controller.capture_live_as_sequence(seq)
        if action == "set_zero":
            if sid in (None, "all"):
                raise ValueError("set_zero requires a specific servo id")
            return self.servo_controller.set_zero_position(sid)
        if action == "save_sequence_config":
            cfg = body.get("config", {})
            return self.servo_controller.save_sequence_config(cfg)
        if action == "load_sequence_config":
            return {"ok": True, "config": self.servo_controller.load_sequence_config()}

        # Basic Actions
        if action == "move":
            if sid in (None, "all"):
                raise ValueError("move requires a specific servo id")
            return self.servo_controller.move_servo(
                sid=sid,
                position=int(body.get("position")),
                speed=body.get("speed"),
                acc=int(body.get("acc", 50)),
            )
        if action == "home":
            return self.servo_controller.move_home(sid=sid)
        if action == "reset_home":
            result = self.servo_controller.reset_home_position(sid=sid)
            config = self.servo_controller.get_config()
            self.save_servo_config(config)
            result["config"] = config
            return result
        if action == "torque":
            enable = bool(body.get("enable", body.get("torque", True)))
            if sid in (None, "all"):
                return self.servo_controller.set_all_torque(enable)
            return self.servo_controller.set_torque(sid, enable)
        if action == "status":
            return self.servo_status(sid=sid)
        raise ValueError(f"Unknown servo action: {action}")

    def start(self):
        if self._http_thread is not None:
            return

        self._http_thread = threading.Thread(target=self._serve_http, name="FCLogHTTPServer", daemon=True)
        self._http_thread.start()
        print(f"[LOG SERVICE] HTTP server listening on http://{self.public_host}:{self.port}")

    def stop(self):
        """Cleanly shut down the HTTP server and release any resources."""
        global _log_service_instance
        print("[LOG SERVICE] Stopping log service HTTP server...")
        with _log_service_lock:
            _log_service_instance = None
        if hasattr(self, 'httpd') and self.httpd:
            try:
                self.httpd.shutdown()
                self.httpd.server_close()
                print("[LOG SERVICE] HTTP server stopped successfully.")
            except Exception as e:
                print(f"[LOG SERVICE] Error stopping HTTP server: {e}")
        try:
            self.vehicle.remove_message_listener("LOG_ENTRY", self._on_log_entry)
            self.vehicle.remove_message_listener("LOG_DATA", self._on_log_data)
            self.vehicle.remove_message_listener("FILE_TRANSFER_PROTOCOL", self._on_ftp)
            self.vehicle.remove_message_listener("PARAM_VALUE", self._on_param_value)
            self.vehicle.remove_message_listener("SYS_STATUS", self._on_sys_status)
            self.vehicle.remove_message_listener("BATTERY_STATUS", self._on_battery_status)
            print("[LOG SERVICE] Removed message listeners from vehicle.")
        except Exception as e:
            print(f"[LOG SERVICE] Error removing message listeners: {e}")


    def vehicle_is_armed(self):
        """True when armed, or when the armed state cannot be read (fail safe)."""
        try:
            return bool(self.vehicle.armed)
        except Exception:
            return True

    def _serve_http(self):
        service = self

        # Endpoints that move servos, change FC/companion state or start heavy MAVLink
        # traffic. They are refused while the vehicle is armed so nothing on the network
        # can drop the payload, rewrite parameters or restart the companion in flight.
        # Videos are large: sending one in flight would crowd out the live stream and telemetry.
        armed_blocked_get = ("/api/logs/latest", "/api/fc-logs/download/", "/videos/")
        armed_blocked_post = {
            "/api/params/write",
            "/api/servo-config",
            "/api/servo-action",
            "/api/system/restart",
            "/api/system/git-pull",
        }

        class Handler(BaseHTTPRequestHandler):
            def _request_host(self):
                return (self.headers.get("Host") or "").rsplit(":", 1)[0].strip("[]").lower()

            def _origin_host(self):
                origin = self.headers.get("Origin")
                if not origin or origin == "null":
                    return None
                return (urlparse(origin).hostname or "").lower()

            def _origin_allowed(self):
                # Browsers send Origin on cross-site requests. Only pages served from the
                # same host (any port, e.g. the :8080 viewer) may call this API.
                origin_host = self._origin_host()
                return origin_host is None or origin_host == self._request_host()

            def _refuse(self, message, status=403):
                print(f"[LOG SERVICE] Refused {self.command} {self.path} from {self.address_string()}: {message}")
                self._send_json({"error": message}, status=status)

            def do_OPTIONS(self):
                self.send_response(204)
                self._cors()
                self.end_headers()

            def do_GET(self):
                parsed = urlparse(self.path)
                if not self._origin_allowed():
                    self._refuse("Cross-origin request refused")
                    return
                if parsed.path.startswith(armed_blocked_get) and service.vehicle_is_armed():
                    self._refuse("Refused while the vehicle is armed", status=409)
                    return
                if parsed.path in ("/", "/webtools"):
                    self.send_response(302)
                    self.send_header("Location", "/webtools/index.html")
                    self.end_headers()
                    return

                if parsed.path == "/api/logs":
                    self._send_json({"logs": service.list_cached_logs()})
                    return

                if parsed.path == "/api/fc-logs":
                    try:
                        self._send_json({"logs": service.list_flight_controller_logs()})
                    except Exception as error:
                        self._send_json({"error": str(error)}, status=500)
                    return

                if parsed.path == "/api/log-download-status":
                    self._send_json(service.log_download_public_status())
                    return

                if parsed.path == "/api/telemetry/battery":
                    self._send_json(service.battery_public_status())
                    return

                # The Pi's address on the network this browser came in on (Wi-Fi or radio),
                # shown in the WebTools menu bar.
                if parsed.path == "/api/address":
                    self._send_json({"ip": self.connection.getsockname()[0]})
                    return

                # Live summary for the WebTools main page.
                if parsed.path == "/api/status":
                    self._send_json({
                        "armed": service.vehicle_is_armed(),
                        "battery": service.battery_public_status(),
                    })
                    return

                if parsed.path == "/api/servo-config":
                    try:
                        self._send_json(service.load_servo_config())
                    except Exception as error:
                        self._send_json({"error": str(error)}, status=500)
                    return

                if parsed.path == "/api/servo-status":
                    try:
                        query = parse_qs(parsed.query)
                        sid = query.get("id", [None])[0]
                        self._send_json(service.servo_status(sid=sid))
                    except Exception as error:
                        self._send_json({"error": str(error)}, status=500)
                    return

                if parsed.path == "/api/params":
                    try:
                        query = parse_qs(parsed.query)
                        refresh = query.get("refresh", ["0"])[0] in {"1", "true", "yes"}
                        self._send_json(service.get_params(refresh=refresh))
                    except Exception as error:
                        self._send_json({"error": str(error)}, status=500)
                    return

                if parsed.path == "/api/codebase-params":
                    try:
                        from core.config_manager import config_manager
                        self._send_json({
                            "params": config_manager.get_full_catalog(),
                            "categories": config_manager.get_categories()
                        })
                    except Exception as error:
                        self._send_json({"error": str(error)}, status=500)
                    return

                if parsed.path == "/api/logs/latest":
                    try:
                        metadata = service.download_latest_log()
                        self._send_json(metadata)
                    except Exception as error:
                        self._send_json({"error": str(error)}, status=500)
                    return

                if parsed.path.startswith("/api/fc-logs/download/"):
                    try:
                        log_id = int(parsed.path.rsplit("/", 1)[-1])
                        query = parse_qs(parsed.query)
                        method = query.get("method", [None])[0]
                        metadata = service.download_log_by_id(log_id, method=method)
                        self._send_json(metadata)
                    except Exception as error:
                        import traceback
                        traceback.print_exc()
                        self._send_json({"error": str(error)}, status=500)
                    return

                if parsed.path == "/api/fc-logs/cancel":
                    try:
                        self._send_json(service.cancel_download())
                    except Exception as error:
                        self._send_json({"error": str(error)}, status=500)
                    return

                if parsed.path.startswith("/logs/"):
                    relative_name = unquote(parsed.path[len("/logs/"):])
                    try:
                        file_path = service.resolve_log_path(relative_name)
                    except FileNotFoundError:
                        self._send_json({"error": "Log not found"}, status=404)
                        return

                    self.send_response(200)
                    self._cors()
                    self.send_header("Content-Type", "application/octet-stream")
                    self.send_header("Content-Length", str(file_path.stat().st_size))
                    self.send_header("Content-Disposition", f'attachment; filename="{file_path.name}"')
                    self.end_headers()
                    with file_path.open("rb") as file_obj:
                        self.wfile.write(file_obj.read())
                    return

                if parsed.path == "/api/videos":
                    try:
                        self._send_json(service.list_videos())
                    except Exception as error:
                        self._send_json({"error": str(error)}, status=500)
                    return

                if parsed.path.startswith("/videos/"):
                    try:
                        file_path = service.resolve_video_path(unquote(parsed.path[len("/videos/"):]))
                    except FileNotFoundError:
                        self._send_json({"error": "Video not found"}, status=404)
                        return
                    self._send_video(file_path, inline="play" in parse_qs(parsed.query))
                    return

                # Same as /logs/ but served inline (no forced download) — used by
                # the Log Finder "Open in Browser" button so the browser can read
                # the binary for in-page analysis tools.
                if parsed.path.startswith("/logs-open/"):
                    relative_name = unquote(parsed.path[len("/logs-open/"):])
                    try:
                        file_path = service.resolve_log_path(relative_name)
                    except FileNotFoundError:
                        self._send_json({"error": "Log not found"}, status=404)
                        return

                    self.send_response(200)
                    self._cors()
                    self.send_header("Content-Type", "application/octet-stream")
                    self.send_header("Content-Length", str(file_path.stat().st_size))
                    self.send_header("Content-Disposition", f'inline; filename="{file_path.name}"')
                    self.end_headers()
                    with file_path.open("rb") as file_obj:
                        self.wfile.write(file_obj.read())
                    return

                if parsed.path.startswith("/webtools/"):
                    relative_web_path = unquote(parsed.path[len("/webtools/"):])
                    if relative_web_path:
                        possible_dir = (service.web_root / relative_web_path).resolve()
                        if possible_dir.is_dir() and not parsed.path.endswith("/"):
                            self.send_response(301)
                            location = parsed.path + "/"
                            if parsed.query:
                                location += "?" + parsed.query
                            self.send_header("Location", location)
                            self.end_headers()
                            return
                    try:
                        asset_path = service.resolve_web_asset(relative_web_path)
                    except FileNotFoundError:
                        self._send_json({"error": "Asset not found"}, status=404)
                        return

                    content_type, _ = mimetypes.guess_type(str(asset_path))
                    self.send_response(200)
                    self._cors()
                    self.send_header("Content-Type", content_type or "application/octet-stream")
                    self.send_header("Content-Length", str(asset_path.stat().st_size))
                    self.end_headers()
                    with asset_path.open("rb") as file_obj:
                        self.wfile.write(file_obj.read())
                    return

                self._send_json({"error": "Not found"}, status=404)

            def do_POST(self):
                parsed = urlparse(self.path)
                # A JSON content type forces a CORS preflight for cross-site callers, and the
                # Origin check rejects them, so a web page elsewhere cannot drive this API.
                content_type = (self.headers.get("Content-Type") or "").split(";")[0].strip().lower()
                if not self._origin_allowed():
                    self._refuse("Cross-origin request refused")
                    return
                if self.headers.get("Content-Length", "0") not in ("", "0") and content_type != "application/json":
                    self._refuse("Content-Type must be application/json", status=415)
                    return
                if parsed.path in armed_blocked_post and service.vehicle_is_armed():
                    self._refuse("Refused while the vehicle is armed", status=409)
                    return
                if parsed.path == "/api/fc-logs/cancel":
                    try:
                        self._send_json(service.cancel_download())
                    except Exception as error:
                        self._send_json({"error": str(error)}, status=500)
                    return

                if parsed.path == "/api/params/write":
                    try:
                        body = self._read_json_body()
                        changes = body.get("changes", [])
                        if not isinstance(changes, list):
                            raise ValueError("changes must be a list")
                        self._send_json(service.write_params(changes))
                    except Exception as error:
                        self._send_json({"error": str(error)}, status=500)
                    return

                if parsed.path == "/api/params/compare":
                    try:
                        body = self._read_json_body()
                        text = body.get("text", "")
                        if not isinstance(text, str):
                            raise ValueError("text must be a string")
                        self._send_json(service.compare_param_text(text))
                    except Exception as error:
                        self._send_json({"error": str(error)}, status=500)
                    return

                if parsed.path == "/api/servo-config":
                    try:
                        body = self._read_json_body()
                        config = service.default_servo_config()
                        for key, value in body.items():
                            if key in config and isinstance(value, dict):
                                config[key].update(value)
                        service.save_servo_config(config)
                        apply_result = service.apply_servo_config(config)
                        self._send_json({"ok": apply_result.get("ok", False), "status": "ok", "apply": apply_result, "config": config})
                    except Exception as error:
                        self._send_json({"error": str(error)}, status=500)
                    return

                if parsed.path == "/api/servo-action":
                    try:
                        body = self._read_json_body()
                        self._send_json(service.servo_action(body))
                    except Exception as error:
                        self._send_json({"error": str(error)}, status=500)
                    return

                if parsed.path == "/api/codebase-params":
                    try:
                        from core.config_manager import config_manager
                        body = self._read_json_body()
                        updates = body.get("updates", {})
                        if not isinstance(updates, dict):
                            raise ValueError("updates must be a dictionary of param_name -> value")
                        saved_params = config_manager.set_many(updates)
                        self._send_json({
                            "ok": True,
                            "updated_count": len(saved_params),
                            "params": config_manager.get_full_catalog(),
                            "categories": config_manager.get_categories()
                        })
                    except Exception as error:
                        self._send_json({"error": str(error)}, status=500)
                    return

                if parsed.path == "/api/codebase-params/reset":
                    try:
                        from core.config_manager import config_manager
                        body = self._read_json_body()
                        param_names = body.get("names", None)
                        reset_params = config_manager.reset_to_defaults(param_names)
                        self._send_json({
                            "ok": True,
                            "reset_count": len(reset_params),
                            "params": config_manager.get_full_catalog(),
                            "categories": config_manager.get_categories()
                        })
                    except Exception as error:
                        self._send_json({"error": str(error)}, status=500)
                    return

                if parsed.path == "/api/system/restart":
                    try:
                        import subprocess
                        # Respond first so the client receives success before services restart
                        self._send_json({
                            "ok": True,
                            "message": "Restarting companion services now..."
                        })

                        def _do_restart():
                            time.sleep(1.0)
                            # On Linux / systemd, restart the system service if configured
                            service_name = os.environ.get("JECH_SYSTEMD_SERVICE", "precision-land.service")
                            try:
                                # Try systemctl restart first
                                res = subprocess.run(["systemctl", "restart", service_name], capture_output=True, timeout=10)
                                if res.returncode == 0:
                                    return
                            except Exception:
                                pass

                            # Fallback: re-execute python process
                            try:
                                import sys
                                print("[SYSTEM] Re-executing Python process...", flush=True)
                                os.execv(sys.executable, [sys.executable] + sys.argv)
                            except Exception as ex:
                                print(f"[SYSTEM] Could not execv, exiting process for manager restart: {ex}", flush=True)
                                os._exit(0)

                        threading.Thread(target=_do_restart, daemon=True).start()
                    except Exception as error:
                        self._send_json({"error": str(error)}, status=500)
                    return

                if parsed.path == "/api/system/git-pull":
                    try:
                        import subprocess
                        project_root = Path(__file__).resolve().parent.parent
                        git_res = subprocess.run(
                            ["git", "pull"],
                            cwd=str(project_root),
                            capture_output=True,
                            text=True,
                            timeout=60
                        )
                        output_msg = git_res.stdout or git_res.stderr or "No output from git pull"
                        self._send_json({
                            "ok": git_res.returncode == 0,
                            "output": output_msg.strip(),
                            "return_code": git_res.returncode
                        })
                    except Exception as error:
                        self._send_json({"error": str(error)}, status=500)
                    return

                self._send_json({"error": "Not found"}, status=404)

            def log_message(self, fmt, *args):
                print(f"[LOG SERVICE] {self.address_string()} - {fmt % args}")

            def _cors(self):
                origin = self.headers.get("Origin")
                if origin and self._origin_allowed():
                    self.send_header("Access-Control-Allow-Origin", origin)
                    self.send_header("Vary", "Origin")
                    self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
                    self.send_header("Access-Control-Allow-Headers", "Content-Type")

            def _send_video(self, file_path, inline=False):
                # Sent in chunks (a long flight does not fit in the Pi's memory) and with Range
                # support, so browsers can seek and resume a download that the link dropped.
                with file_path.open("rb") as file_obj:
                    size = os.fstat(file_obj.fileno()).st_size
                    try:
                        byte_range = parse_byte_range(self.headers.get("Range"), size)
                    except ValueError:
                        self.send_response(416)
                        self._cors()
                        self.send_header("Content-Range", f"bytes */{size}")
                        self.send_header("Content-Length", "0")
                        self.end_headers()
                        return
                    start, end = byte_range or (0, size - 1)
                    remaining = end - start + 1
                    self.send_response(206 if byte_range else 200)
                    self._cors()
                    self.send_header("Content-Type", mimetypes.guess_type(file_path.name)[0] or "application/octet-stream")
                    self.send_header("Content-Length", str(remaining))
                    self.send_header("Accept-Ranges", "bytes")
                    self.send_header("Last-Modified", self.date_time_string(os.fstat(file_obj.fileno()).st_mtime))
                    if byte_range:
                        self.send_header("Content-Range", f"bytes {start}-{end}/{size}")
                    disposition = "inline" if inline else "attachment"
                    self.send_header("Content-Disposition", f'{disposition}; filename="{file_path.name}"')
                    self.end_headers()
                    file_obj.seek(start)
                    try:
                        while remaining > 0:
                            if service.vehicle_is_armed():
                                print(f"[LOG SERVICE] Video transfer stopped (vehicle armed): {file_path.name}")
                                self.close_connection = True
                                return
                            chunk = file_obj.read(min(service.VIDEO_CHUNK_SIZE, remaining))
                            if not chunk:
                                return
                            self.wfile.write(chunk)
                            remaining -= len(chunk)
                    except (BrokenPipeError, ConnectionError):
                        return  # browser cancelled, or seeked in the player

            def _read_json_body(self):
                length = int(self.headers.get("Content-Length", "0"))
                if length <= 0:
                    return {}
                return json.loads(self.rfile.read(length).decode("utf-8"))

            def _send_json(self, payload, status=200):
                body = json.dumps(payload).encode("utf-8")
                self.send_response(status)
                self._cors()
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)

        self.httpd = ThreadingHTTPServer((self.host, self.port), Handler)
        try:
            self.httpd.serve_forever()
        except Exception as e:
            print(f"[LOG SERVICE] HTTP server exception/shutdown: {e}")

    def _on_log_entry(self, vehicle, name, message):
        entry = {
            "id": int(message.id),
            "num_logs": int(message.num_logs),
            "last_log_num": int(message.last_log_num),
            "size": int(message.size),
            "time_utc": int(message.time_utc),
        }

        with self._list_lock:
            self._list_entries[entry["id"]] = entry
            expected = max((item["num_logs"] for item in self._list_entries.values()), default=0)
            if expected > 0 and len(self._list_entries) >= expected:
                self._list_event.set()

    def _on_log_data(self, vehicle, name, message):
        """Route LOG_DATA to an active QGC-style chunk download if log id matches."""
        with self._stream_cv:
            st = self._stream_state
            if st is None or int(message.id) != st["log_id"]:
                return
            fh = st["fh"]
            ofs = int(message.ofs)
            cnt = int(message.count)
            expected = int(st["expected_size"])
            if ofs % self.LOG_DATA_LEN != 0 or ofs > expected:
                return
            cs = st.get("chunk_size", self.QGC_CHUNK_SIZE)
            chunk = ofs // cs
            if chunk != st["current_chunk"]:
                return

            bin_index = (ofs - chunk * cs) // self.LOG_DATA_LEN
            if bin_index >= len(st["chunk_table"]):
                return

            payload = bytes(message.data[:cnt])
            fh.seek(ofs)
            fh.write(payload)

            if ofs not in st["written_offsets"]:
                st["written_offsets"].add(ofs)
                st["written_ranges"].append((ofs, cnt))
                st["bytes_written"] += cnt
                st["rate_bytes"] += cnt
                st["rate_packets"] += 1

            if not st["chunk_table"][bin_index]:
                st["chunk_table"][bin_index] = True
                st["missing_bins"] = max(0, st["missing_bins"] - 1)
            st["last_ts"] = time.time()

            self._qgc_update_rates_locked(st)
            if self._qgc_log_complete_locked(st):
                st["complete"] = True
                self._stream_cv.notify_all()
            elif self._qgc_chunk_complete_locked(st):
                self._qgc_advance_chunk_locked(st)
                self._qgc_request_missing_range_locked(st)
                self._stream_cv.notify_all()
            elif st["rate_packets"] % 50 == 0:
                self._stream_cv.notify_all()

    def _send_log_request_list(self):
        master = self.vehicle._master
        master.mav.log_request_list_send(master.target_system, master.target_component, 0, 0xFFFF)

    def _send_log_request_data(self, log_id, offset, count):
        master = self.vehicle._master
        master.mav.log_request_data_send(master.target_system, master.target_component, log_id, offset, count)

    def _send_log_request_end(self):
        master = self.vehicle._master
        master.mav.log_request_end_send(master.target_system, master.target_component)

    @staticmethod
    def _param_type_to_mavlink(ptype):
        mapping = {
            1: mavutil.mavlink.MAV_PARAM_TYPE_INT8,
            2: mavutil.mavlink.MAV_PARAM_TYPE_INT16,
            3: mavutil.mavlink.MAV_PARAM_TYPE_INT32,
            4: mavutil.mavlink.MAV_PARAM_TYPE_REAL32,
        }
        return mapping.get(int(ptype or 0), mavutil.mavlink.MAV_PARAM_TYPE_REAL32)

    @staticmethod
    def _mavlink_type_to_pack_type(ptype):
        mapping = {
            mavutil.mavlink.MAV_PARAM_TYPE_INT8: 1,
            mavutil.mavlink.MAV_PARAM_TYPE_UINT8: 1,
            mavutil.mavlink.MAV_PARAM_TYPE_INT16: 2,
            mavutil.mavlink.MAV_PARAM_TYPE_UINT16: 2,
            mavutil.mavlink.MAV_PARAM_TYPE_INT32: 3,
            mavutil.mavlink.MAV_PARAM_TYPE_UINT32: 3,
            mavutil.mavlink.MAV_PARAM_TYPE_REAL32: 4,
        }
        return mapping.get(int(ptype or 0), 4)

    @staticmethod
    def _param_close_enough(a, b):
        return abs(float(a) - float(b)) <= max(1.0e-6, abs(float(b)) * 1.0e-6)

    @staticmethod
    def parse_param_text(text):
        params = {}
        for lineno, raw_line in enumerate(text.splitlines(), start=1):
            line = raw_line.strip()
            if not line or line.startswith("#"):
                continue
            if "#" in line:
                line = line.split("#", 1)[0].strip()
            if not line:
                continue
            if "," in line:
                parts = [part.strip() for part in line.split(",", 1)]
            else:
                parts = line.split()
            if len(parts) < 2:
                raise ValueError(f"Invalid .param line {lineno}: {raw_line}")
            name = parts[0].strip()
            if not name:
                raise ValueError(f"Invalid .param line {lineno}: missing parameter name")
            try:
                value = float(parts[1])
            except ValueError as exc:
                raise ValueError(f"Invalid value for {name} on line {lineno}") from exc
            params[name] = value
        if not params:
            raise ValueError("No parameters found in uploaded file")
        return params

    def _build_ftp_settings(self):
        return MAVFTPSettings([
            ("debug", int, 0),
            ("pkt_loss_tx", int, 0),
            ("pkt_loss_rx", int, 0),
            ("max_backlog", int, 40),
            ("burst_read_size", int, 239),
            ("write_size", int, 239),
            ("write_qsize", int, 5),
            ("idle_detection_time", float, 3.7),
            ("read_retry_time", float, 1.0),
            ("retry_time", float, 0.5),
        ])

    def refresh_params_from_fc(self):
        with self._download_lock:
            print("[PARAM SERVICE] Fetching CUAV parameters via MAVFTP param pack")
            while not self.ftp_master.msg_queue.empty():
                self.ftp_master.msg_queue.get()

            ftp = MAVFTP(self.ftp_master, self.ftp_master.target_system, self.ftp_master.target_component, self._build_ftp_settings())
            pack_path = self.cache_dir / "cuav_param.pck"
            res = ftp.cmd_get(["@PARAM/param.pck", str(pack_path)])
            if res.error_code != FtpError.Success:
                raise RuntimeError(f"MAVFTP parameter fetch initiation failed: {res.error_code}")
            res = ftp.process_ftp_reply("getparams", timeout=float(os.environ.get("JECH_PARAM_DOWNLOAD_TIMEOUT_SEC", "180")))
            if res.error_code != FtpError.Success:
                raise RuntimeError(f"MAVFTP parameter fetch failed: {res.error_code}")

            data = pack_path.read_bytes()
            pdata = MAVFTP.ftp_param_decode(data)
            if pdata is None:
                raise RuntimeError("Could not decode parameter pack")
            values = {}
            for name, value, ptype in pdata.params:
                values[name.decode("utf-8")] = (value, ptype)
            params = {
                name: {"value": float(value), "type": int(ptype)}
                for name, (value, ptype) in sorted(values.items(), key=lambda item: item[0].split("_"))
            }
            if not params:
                raise RuntimeError("No parameters decoded from CUAV")
            self._param_cache = params
            self._param_cache_loaded_at = time.time()
            print(f"[PARAM SERVICE] Loaded {len(params)} CUAV parameters")
            return self.get_params(refresh=False)

    def get_params(self, refresh=False):
        if refresh or not self._param_cache:
            return self.refresh_params_from_fc()
        return {
            "params": self._param_cache,
            "count": len(self._param_cache),
            "loaded_at": int(self._param_cache_loaded_at),
        }

    def compare_param_text(self, text):
        current = self.get_params(refresh=False)["params"]
        uploaded = self.parse_param_text(text)
        changes = []
        missing = []
        unchanged = 0
        for name in sorted(uploaded.keys(), key=lambda item: item.split("_")):
            target = uploaded[name]
            if name not in current:
                missing.append({"name": name, "to": target})
                continue
            old = float(current[name]["value"])
            if self._param_close_enough(old, target):
                unchanged += 1
                continue
            changes.append({
                "name": name,
                "from": old,
                "to": target,
                "type": int(current[name].get("type", 4)),
            })
        return {
            "changes": changes,
            "missing": missing,
            "unchanged": unchanged,
            "uploaded_count": len(uploaded),
            "current_count": len(current),
        }

    def write_params(self, changes):
        with self._download_lock:
            if not self._param_cache:
                self.refresh_params_from_fc()
            results = []
            for item in changes:
                name = str(item.get("name", "")).strip()
                if not name:
                    raise ValueError("Parameter name is required")
                if len(name.encode("ascii", errors="ignore")) > 16:
                    raise ValueError(f"Parameter name is too long for MAVLink PARAM_SET: {name}")
                if "to" not in item:
                    raise ValueError(f"Missing target value for {name}")
                target_value = float(item["to"])
                cached = self._param_cache.get(name, {})
                pack_type = int(item.get("type") or cached.get("type") or 4)
                mav_type = self._param_type_to_mavlink(pack_type)
                ack = self._write_one_param(name, target_value, mav_type)
                ack_pack_type = self._mavlink_type_to_pack_type(ack.get("type", mav_type))
                self._param_cache[name] = {"value": float(ack["value"]), "type": ack_pack_type}
                results.append({
                    "name": name,
                    "from": item.get("from", cached.get("value")),
                    "to": target_value,
                    "verified": self._param_close_enough(ack["value"], target_value),
                    "actual": float(ack["value"]),
                    "type": ack_pack_type,
                })
                time.sleep(float(os.environ.get("JECH_PARAM_WRITE_GAP_SEC", "0.05")))
            self._param_cache_loaded_at = time.time()
            return {"written": results, "count": len(results)}

    def _write_one_param(self, name, value, mav_type):
        master = self.vehicle._master
        pid = name.encode("ascii", errors="ignore")[:16].ljust(16, b"\x00")
        waiter = {"event": threading.Event(), "value": None, "type": None}
        with self._param_value_lock:
            self._param_value_waiters[name] = waiter
        try:
            for attempt in range(3):
                master.mav.param_set_send(master.target_system, master.target_component, pid, float(value), int(mav_type))
                if waiter["event"].wait(timeout=float(os.environ.get("JECH_PARAM_ACK_TIMEOUT_SEC", "2.0"))):
                    return {"value": float(waiter["value"]), "type": int(waiter["type"] or mav_type)}
                print(f"[PARAM SERVICE] PARAM_SET retry {attempt + 1} for {name}")
            raise RuntimeError(f"No PARAM_VALUE acknowledgement for {name}")
        finally:
            with self._param_value_lock:
                self._param_value_waiters.pop(name, None)

    def _set_telemetry_streams(self, rate_hz):
        master = self.vehicle._master
        streams = (
            mavutil.mavlink.MAV_DATA_STREAM_ALL,
            mavutil.mavlink.MAV_DATA_STREAM_RAW_SENSORS,
            mavutil.mavlink.MAV_DATA_STREAM_EXTENDED_STATUS,
            mavutil.mavlink.MAV_DATA_STREAM_RC_CHANNELS,
            mavutil.mavlink.MAV_DATA_STREAM_RAW_CONTROLLER,
            mavutil.mavlink.MAV_DATA_STREAM_POSITION,
            mavutil.mavlink.MAV_DATA_STREAM_EXTRA1,
            mavutil.mavlink.MAV_DATA_STREAM_EXTRA2,
            mavutil.mavlink.MAV_DATA_STREAM_EXTRA3,
        )
        for stream_id in streams:
            master.mav.request_data_stream_send(
                master.target_system,
                master.target_component,
                stream_id,
                rate_hz,
                1 if rate_hz > 0 else 0,
            )

    def _qgc_num_chunks(self, expected_size, chunk_size=None):
        cs = chunk_size or self.QGC_CHUNK_SIZE
        return max(1, (int(expected_size) + cs - 1) // cs)

    def _qgc_chunk_bins(self, expected_size, chunk, chunk_bins=None, chunk_size=None):
        cb = chunk_bins or self.QGC_CHUNK_BINS
        cs = chunk_size or (self.LOG_DATA_LEN * cb)
        remaining = max(0, int(expected_size) - int(chunk) * cs)
        bins = (remaining + self.LOG_DATA_LEN - 1) // self.LOG_DATA_LEN
        return max(1, min(cb, bins))

    def _qgc_chunk_complete_locked(self, st):
        return bool(st["chunk_table"]) and st.get("missing_bins", len(st["chunk_table"])) == 0

    def _qgc_log_complete_locked(self, st):
        cs = st.get("chunk_size", self.QGC_CHUNK_SIZE)
        return self._qgc_chunk_complete_locked(st) and (
            st["current_chunk"] + 1 == self._qgc_num_chunks(st["expected_size"], chunk_size=cs)
        )

    def _qgc_advance_chunk_locked(self, st):
        st["current_chunk"] += 1
        cb = st.get("chunk_bins", self.QGC_CHUNK_BINS)
        cs = st.get("chunk_size", self.QGC_CHUNK_SIZE)
        num_bins = self._qgc_chunk_bins(st["expected_size"], st["current_chunk"], chunk_bins=cb, chunk_size=cs)
        st["chunk_table"] = [False] * num_bins
        st["missing_bins"] = num_bins
        st["chunk_requested"] = False

    def _qgc_update_rates_locked(self, st):
        now = time.time()
        dt = now - st["last_rate_ts"]
        if dt < 1.0:
            return
        st["current_rate_bps"] = st["rate_bytes"] / max(dt, 0.000001)
        st["packet_rate"] = st["rate_packets"] / max(dt, 0.000001)
        total_dt = max(now - st["start_ts"], 0.000001)
        st["average_rate_bps"] = st["bytes_written"] / total_dt
        st["rate_bytes"] = 0
        st["rate_packets"] = 0
        st["last_rate_ts"] = now

    def _qgc_request_missing_range_locked(self, st):
        if self._qgc_chunk_complete_locked(st):
            return
        start = 0
        while start < len(st["chunk_table"]) and st["chunk_table"][start]:
            start += 1
        if start >= len(st["chunk_table"]):
            return
        end = len(st["chunk_table"])
        cs = st.get("chunk_size", self.QGC_CHUNK_SIZE)
        offset = st["current_chunk"] * cs + start * self.LOG_DATA_LEN
        count = (end - start) * self.LOG_DATA_LEN
        if count <= 0:
            return
        master = self.vehicle._master
        master.mav.log_request_data_send(master.target_system, master.target_component, st["log_id"], offset, count)
        if st.get("chunk_requested", False):
            st["retries"] += 1
        else:
            st["chunk_requested"] = True
        st["last_request_ts"] = time.time()

    def fetch_log_list(self, timeout=8.0, attempts=2):
        try:
            for _ in range(attempts):
                with self._list_lock:
                    self._list_entries = {}
                    self._list_event.clear()

                self._send_log_request_list()
                self._list_event.wait(timeout=timeout)
                time.sleep(0.5)

                with self._list_lock:
                    entries = list(self._list_entries.values())
                if entries:
                    return entries

            return []
        except Exception as error:
            print(f"[LOG SERVICE] LOG_REQUEST_LIST failed: {error}")
            return []

    def get_latest_entry(self):
        entries = self.fetch_log_list()
        if not entries:
            raise RuntimeError("No logs reported by the flight controller")
        return max(entries, key=lambda item: item["id"])

    def list_flight_controller_logs(self):
        mav_entries = {item["id"]: item for item in self.fetch_log_list()}
        if not mav_entries:
            return []

        all_ids = sorted(mav_entries.keys(), reverse=True)
        latest_id = max(all_ids)
        payload = []
        for log_id in all_ids:
            mav_entry = mav_entries.get(log_id, {})
            entry = {
                "id": log_id,
                "size": mav_entry.get("size", 0),
                "time_utc": mav_entry.get("time_utc", 0),
            }
            file_name = self._build_filename(entry)
            cached_path = self.cache_dir / file_name
            payload.append({
                "id": log_id,
                "size": entry["size"],
                "time_utc": entry["time_utc"],
                "is_latest": log_id == latest_id,
                "cached": cached_path.exists() and (entry["size"] == 0 or cached_path.stat().st_size == entry["size"]),
                "cached_name": file_name,
                "transfer_method": "mavftp",
            })
        return payload

    def _build_filename(self, entry):
        if entry["time_utc"] > 0:
            timestamp = time.strftime("%Y-%m-%d_%H-%M-%S", time.gmtime(entry["time_utc"]))
        else:
            timestamp = "unknown-time"
        return f"log_{entry['id']:05d}_{timestamp}.bin"

    def download_latest_log(self):
        print("Not doing it")

    def _download_entry_via_mavftp(self, entry, file_path):
        log_id = entry["id"]
        expected = int(entry["size"])
        print(f"[LOG SERVICE] Downloading FC log {log_id} via MAVFTP -> {file_path}")
        
        now = time.time()
        st = {
            "log_id": log_id,
            "expected_size": expected,
            "bytes_written": 0,
            "fh": None,
            "path": file_path,
            "rate_bytes": 0,
            "rate_packets": 0,
            "current_rate_bps": 0.0,
            "average_rate_bps": 0.0,
            "packet_rate": 0.0,
            "start_ts": now,
            "last_rate_ts": now,
            "last_ts": now,
            "complete": False,
            "transfer_method": "mavftp",
        }
        with self._stream_cv:
            self._stream_state = st
            
        try:
            from core.config_manager import config_manager
            max_backlog = int(config_manager.get("FC_LOG_FTP_MAX_BACKLOG", 160))
            burst_size = int(config_manager.get("FC_LOG_FTP_BURST_SIZE", 239))
            idle_detection = float(config_manager.get("FC_LOG_FTP_IDLE_DETECTION", 3.5))
            read_retry = float(config_manager.get("FC_LOG_FTP_READ_RETRY", 1.0))
            retry_time = float(config_manager.get("FC_LOG_FTP_RETRY", 0.5))
            pause_telem = bool(config_manager.get("FC_LOG_PAUSE_TELEMETRY", self.PAUSE_TELEMETRY_DURING_DOWNLOAD))
            wall_timeout = float(config_manager.get("FC_LOG_DOWNLOAD_TIMEOUT", self.LOG_DOWNLOAD_WALL_TIMEOUT_SEC))
        except Exception:
            max_backlog = 160
            burst_size = 239
            idle_detection = 3.5
            read_retry = 1.0
            retry_time = 0.5
            pause_telem = self.PAUSE_TELEMETRY_DURING_DOWNLOAD
            wall_timeout = self.LOG_DOWNLOAD_WALL_TIMEOUT_SEC

        if pause_telem:
            try:
                print("[LOG SERVICE] Pausing telemetry streams to maximize Ethernet MAVFTP bandwidth...")
                self._set_telemetry_streams(0)
            except Exception as te:
                print(f"[LOG SERVICE] Warning: could not pause telemetry streams: {te}")

        settings = MAVFTPSettings([
            ("debug", int, 0),
            ("pkt_loss_tx", int, 0),
            ("pkt_loss_rx", int, 0),
            ("max_backlog", int, max_backlog),        # Configured window for Ethernet throughput
            ("burst_read_size", int, burst_size),
            ("write_size", int, burst_size),
            ("write_qsize", int, 5),
            ("idle_detection_time", float, idle_detection),
            ("read_retry_time", float, read_retry),
            ("retry_time", float, retry_time),
        ])
        
        try:
            ftp = MAVFTP(self.ftp_master, self.ftp_master.target_system, self.ftp_master.target_component, settings)
            remote_path = f"/APM/LOGS/{int(log_id):08d}.BIN"
            
            def ftp_progress_callback(percentage):
                now_cb = time.time()
                with self._stream_cv:
                    if st.get("cancelled", False):
                        raise RuntimeError(f"Log {log_id} MAVFTP download cancelled by operator")
                    dt = max(now_cb - st["last_rate_ts"], 0.000001)
                    if dt >= 1.0 or ftp.read_total >= expected:
                        bytes_diff = ftp.read_total - st["bytes_written"]
                        st["current_rate_bps"] = bytes_diff / dt
                        st["last_rate_ts"] = now_cb
                        st["bytes_written"] = ftp.read_total
                    st["average_rate_bps"] = ftp.read_total / max(now_cb - st["start_ts"], 0.000001)

            # clear queue
            while not self.ftp_master.msg_queue.empty():
                self.ftp_master.msg_queue.get()
                
            res = ftp.cmd_get([remote_path, str(file_path)], progress_callback=ftp_progress_callback)
            if res.error_code != FtpError.Success:
                raise RuntimeError(f"MAVFTP download initiation failed: {res.error_code}")
            
            # Ensure timeout is generous enough for large logs even if env var was set low
            timeout_sec = max(
                float(wall_timeout),
                float(expected) / 10000.0 + 300.0,
                3600.0
            )
            res = ftp.process_ftp_reply("get", timeout=timeout_sec)
            if res.error_code != FtpError.Success:
                raise RuntimeError(f"MAVFTP download failed: {res.error_code}")
                
            with self._stream_cv:
                st["complete"] = True
                
        finally:
            if pause_telem:
                try:
                    print("[LOG SERVICE] Restoring telemetry streams after log download...")
                    self._set_telemetry_streams(4)
                except Exception as te:
                    print(f"[LOG SERVICE] Warning: could not restore telemetry streams: {te}")
            with self._stream_cv:
                self._stream_state = None
                
        file_size = file_path.stat().st_size
        elapsed = max(time.time() - st["start_ts"], 0.000001)
        print(f"[LOG SERVICE] MAVFTP download complete: log {log_id}, size {file_size}, {file_size / elapsed / 1024.0:.1f} KB/s")

    def _download_entry_via_log_request(self, entry, file_path):
        """
        High-speed QGC-style LOG_REQUEST_DATA download with configurable chunk size
        and silence retry timeout, streaming over Ethernet UDP at 400-600+ KB/s.
        """
        log_id = entry["id"]
        expected = int(entry["size"])
        try:
            from core.config_manager import config_manager
            chunk_bins = int(config_manager.get("FC_LOG_QGC_CHUNK_BINS", self.QGC_CHUNK_BINS))
            retry_sec = float(config_manager.get("FC_LOG_QGC_RETRY_SEC", self.QGC_DATA_TIMEOUT_SEC))
            pause_telem = bool(config_manager.get("FC_LOG_PAUSE_TELEMETRY", self.PAUSE_TELEMETRY_DURING_DOWNLOAD))
            wall_timeout = float(config_manager.get("FC_LOG_DOWNLOAD_TIMEOUT", self.LOG_DOWNLOAD_WALL_TIMEOUT_SEC))
        except Exception:
            chunk_bins = self.QGC_CHUNK_BINS
            retry_sec = self.QGC_DATA_TIMEOUT_SEC
            pause_telem = self.PAUSE_TELEMETRY_DURING_DOWNLOAD
            wall_timeout = self.LOG_DOWNLOAD_WALL_TIMEOUT_SEC

        chunk_size = self.LOG_DATA_LEN * chunk_bins
        initial_bins = self._qgc_chunk_bins(expected, 0, chunk_bins=chunk_bins, chunk_size=chunk_size)
        print(f"[LOG SERVICE] Downloading FC log {log_id} via QGC Fast ({chunk_bins} bins/chunk, retry {retry_sec}s) -> {file_path}")
        fh = file_path.open("wb")
        fh.truncate(expected)
        now = time.time()
        st = {
            "log_id": log_id,
            "expected_size": expected,
            "bytes_written": 0,
            "fh": fh,
            "path": file_path,
            "current_chunk": 0,
            "chunk_bins": chunk_bins,
            "chunk_size": chunk_size,
            "retry_sec": retry_sec,
            "pause_telemetry": pause_telem,
            "wall_timeout": wall_timeout,
            "chunk_table": [False] * initial_bins,
            "missing_bins": initial_bins,
            "written_offsets": set(),
            "written_ranges": [],
            "rate_bytes": 0,
            "rate_packets": 0,
            "current_rate_bps": 0.0,
            "average_rate_bps": 0.0,
            "packet_rate": 0.0,
            "retries": 0,
            "start_ts": now,
            "last_rate_ts": now,
            "last_ts": now,
            "last_request_ts": 0.0,
            "complete": False,
            "transfer_method": "qgc_log_request_data",
        }
        with self._stream_cv:
            self._stream_state = st
        try:
            if pause_telem:
                try:
                    print("[LOG SERVICE] Pausing telemetry streams to maximize Ethernet bandwidth...")
                    self._set_telemetry_streams(0)
                except Exception as te:
                    print(f"[LOG SERVICE] Warning: could not pause telemetry streams: {te}")
            with self._stream_cv:
                self._qgc_request_missing_range_locked(st)

            timeout_sec = max(
                float(wall_timeout),
                float(expected) / 20000.0 + 300.0,
                3600.0
            )
            deadline = time.monotonic() + timeout_sec
            while time.monotonic() < deadline:
                with self._stream_cv:
                    if st.get("cancelled", False):
                        raise RuntimeError(f"Log {log_id} download cancelled by operator")
                    if st["complete"]:
                        break
                    self._stream_cv.wait(timeout=0.05)
                    if st.get("cancelled", False):
                        raise RuntimeError(f"Log {log_id} download cancelled by operator")
                    if st["complete"]:
                        break
                    now_t = time.time()
                    if now_t - st["last_ts"] >= retry_sec:
                        self._qgc_request_missing_range_locked(st)
                        st["last_ts"] = now_t
                    self._qgc_update_rates_locked(st)
            with self._stream_cv:
                ok = st["complete"]
                unique_bytes = sum(count for _ofs, count in st["written_ranges"])
            if not ok:
                raise RuntimeError(
                    f"Log {log_id} download incomplete or timed out "
                    f"(got {unique_bytes} of {expected} B, chunk {st['current_chunk']}, "
                    f"missing {st['missing_bins']} bins)"
                )
        finally:
            fh.flush()
            fh.close()
            if pause_telem:
                try:
                    print("[LOG SERVICE] Restoring telemetry streams after log download...")
                    self._set_telemetry_streams(4)
                except Exception as te:
                    print(f"[LOG SERVICE] Warning: could not restore telemetry streams: {te}")
            with self._stream_cv:
                self._stream_state = None
            try:
                self._send_log_request_end()
            except Exception:
                pass

        file_size = file_path.stat().st_size
        elapsed = max(time.time() - st["start_ts"], 0.000001)
        print(f"[LOG SERVICE] QGC download complete: log {log_id}, size {file_size}, {file_size / elapsed / 1024.0:.1f} KB/s")

    def _watch_arming_during_download(self, done_event):
        """Cancel the transfer if the vehicle arms: a download pauses all telemetry streams."""
        while not done_event.wait(0.5):
            if self.vehicle_is_armed():
                print("[LOG SERVICE] Vehicle armed during log download: cancelling to restore telemetry.")
                self.cancel_download()
                return

    def _download_entry(self, entry, method=None):
        # A download sets every flight-controller data stream to 0 Hz for its whole
        # duration, so it must never start (or keep running) while the vehicle is armed.
        if self.vehicle_is_armed():
            raise RuntimeError("Log download refused while the vehicle is armed")
        done_event = threading.Event()
        threading.Thread(target=self._watch_arming_during_download, args=(done_event,),
                         name="LogDownloadArmWatch", daemon=True).start()
        try:
            return self._download_entry_locked(entry, method)
        finally:
            done_event.set()

    def _download_entry_locked(self, entry, method=None):
        with self._download_lock:
            if not method:
                try:
                    from core.config_manager import config_manager
                    method = config_manager.get("FC_LOG_DEFAULT_METHOD", "qgc")
                except Exception:
                    method = "qgc"
            method = str(method).strip().lower()
            if method not in ("qgc", "mavftp"):
                method = "qgc"

            method_label = "QGC Fast (400-600 KB/s)" if method == "qgc" else "MAVFTP"
            self._flight_log_download_enter(f"Saving flight log id {entry['id']} to companion via {method_label}")
            try:
                file_name = self._build_filename(entry)
                file_path = self.cache_dir / file_name

                if file_path.exists() and file_path.stat().st_size == entry["size"]:
                    return self._metadata_for_path(file_path, entry, method=method)

                if entry["size"] <= 0:
                    raise RuntimeError(
                        f"Log {entry['id']} cannot be downloaded because the controller did not report a valid size"
                    )

                if file_path.exists():
                    file_path.unlink()
                try:
                    if method == "mavftp":
                        self._download_entry_via_mavftp(entry, file_path)
                    else:
                        self._download_entry_via_log_request(entry, file_path)
                except Exception:
                    if file_path.exists():
                        file_path.unlink()
                    raise
                return self._metadata_for_path(file_path, entry, method=method)
            finally:
                self._flight_log_download_leave()

    def download_log_by_id(self, log_id, method=None):
        inventory = self.list_flight_controller_logs()
        match = next((item for item in inventory if item["id"] == log_id), None)
        if match is None:
            raise RuntimeError(f"Log id {log_id} not reported by the flight controller")
        entry = {
            "id": match["id"],
            "size": match["size"],
            "time_utc": match["time_utc"],
        }
        return self._download_entry(entry, method=method)

    def _metadata_for_path(self, file_path, entry=None, method="qgc"):
        stat = file_path.stat()
        payload = {
            "name": file_path.name,
            "rel_path": file_path.name,
            "url": f"/logs/{file_path.name}",
            "size": stat.st_size,
            "modified_at": int(stat.st_mtime),
            "transfer_method": "mavftp" if method == "mavftp" else "qgc_log_request_data",
        }
        if entry is not None:
            payload["log_id"] = entry["id"]
            payload["time_utc"] = entry["time_utc"]
        return payload

    def list_cached_logs(self):
        logs = []
        for file_path in sorted(self.cache_dir.glob("*.bin"), key=lambda item: item.stat().st_mtime, reverse=True):
            logs.append(self._metadata_for_path(file_path))
        return logs

    @staticmethod
    def _resolve_inside(root, relative_name):
        """Resolve relative_name under root; refuse absolute paths, '..' and symlink escapes."""
        root = Path(root).resolve()
        if not relative_name or Path(relative_name).is_absolute() or "\x00" in relative_name:
            raise FileNotFoundError(relative_name)
        candidate = (root / relative_name).resolve()
        if candidate != root and root not in candidate.parents:
            raise FileNotFoundError(relative_name)
        return candidate

    def resolve_log_path(self, relative_name):
        candidate = self._resolve_inside(self.cache_dir, relative_name)
        if not candidate.is_file():
            raise FileNotFoundError(relative_name)
        return candidate

    def resolve_video_path(self, relative_name):
        candidate = self._resolve_inside(self.recordings_dir, relative_name)
        if not candidate.is_file() or candidate.suffix.lower() not in self.VIDEO_EXTENSIONS:
            raise FileNotFoundError(relative_name)
        return candidate

    def list_videos(self):
        """Armed-flight recordings, newest first."""
        armed = self.vehicle_is_armed()
        now = time.time()
        videos = []
        for file_path in self.recordings_dir.rglob("*"):
            if file_path.suffix.lower() not in self.VIDEO_EXTENSIONS:
                continue
            try:
                stat = file_path.stat()
            except OSError:
                continue
            relative = file_path.relative_to(self.recordings_dir).as_posix()
            # Start time comes from the path: <DDMMYYYY>/<drone>_<HHMMSS>[_partN].mp4
            match = re.search(r"(\d{8})/.*_(\d{6})(?:_part\d+)?\.\w+$", relative)
            started = None
            if match:
                try:
                    started = datetime.strptime("".join(match.groups()), "%d%m%Y%H%M%S").isoformat()
                except ValueError:
                    pass
            videos.append({
                "name": file_path.name,
                "path": relative,
                "url": "/videos/" + quote(relative),
                "size": stat.st_size,
                "started": started or datetime.fromtimestamp(stat.st_mtime).isoformat(timespec="seconds"),
                "playable": file_path.suffix.lower() == ".mp4",
                # Still being written: armed now and touched in the last few seconds.
                "recording": armed and now - stat.st_mtime < 10,
            })
        videos.sort(key=lambda item: (item["started"], item["name"]), reverse=True)
        return {"videos": videos, "armed": armed}

    def resolve_web_asset(self, relative_name):
        relative_name = relative_name or "index.html"
        candidate = self._resolve_inside(self.web_root, relative_name)
        if candidate.is_dir():
            candidate = candidate / "index.html"
        if not candidate.exists():
            raise FileNotFoundError(relative_name)
        return candidate

    # ----------------------------------------------------------------
    # Auto-download latest log on disarm (QGC LOG_REQUEST_DATA chunks; progress via /api/log-download-status)
    # ----------------------------------------------------------------

    def auto_download_latest_log(self):
        """
        Triggered when the drone disarms. Auto-download is disabled.
        Please download manually from logfinder.
        """
        print("[LOG SERVICE] Auto-download disabled. Please download logs manually from logfinder.")
        return

    def _auto_download_worker(self):
        self._auto_download_in_progress = True
        self._set_auto_download_msg("Disarm: waiting 5s for FC to finalize log file…")
        print("[LOG SERVICE] Drone disarmed – waiting 5s for FC to finalize log...")
        time.sleep(5)
        try:
            self._set_auto_download_msg("Disarm: downloading latest log (QGC LOG_REQUEST_DATA)…")
            print("[LOG SERVICE] Starting auto-download of latest flight log…")
            metadata = self.download_latest_log()
            print(
                f"[LOG SERVICE] [OK] Auto-download complete: {metadata['name']} "
                f"({metadata['size']} bytes) -> {self.cache_dir / metadata['name']}"
            )
        except Exception as err:
            print(f"[LOG SERVICE] [FAIL] Auto-download of latest log failed: {err}")
        finally:
            self._auto_download_in_progress = False
            self._set_auto_download_msg("")


_log_service_instance = None
_log_service_lock = threading.Lock()

def start_log_services(vehicle):
    global _log_service_instance
    with _log_service_lock:
        if _log_service_instance is not None:
            print("[LOG SERVICE] Log service is already running. Returning existing instance.")
            return _log_service_instance

        cache_dir = os.environ.get(
            "JECH_FC_LOG_CACHE_DIR",
            str(Path(__file__).resolve().parent.parent / "downloaded_logs"),
        )
        web_root = os.environ.get(
            "JECH_WEBTOOLS_DIR",
            str(Path(__file__).resolve().parent.parent / "webtools"),
        )
        # The UI expects to reach the Pi at `victoris.local` by default.
        # To allow external devices on the same network to connect, bind the HTTP server to 0.0.0.0 (all interfaces).
        host_public = os.environ.get("JECH_FC_LOG_HOST", "victoris.local")
        host_bind = os.environ.get("JECH_FC_LOG_BIND", "0.0.0.0")
        port = int(os.environ.get("JECH_FC_LOG_PORT", "8765"))

        service = FlightControllerLogService(
            vehicle,
            cache_dir=cache_dir,
            web_root=web_root,
            host=host_bind,
            port=port,
            public_host=host_public,
        )
        service.start()
        _log_service_instance = service
        return service
