"""
Precision Landing System with Firebase Remote Dispatch Integration

NOTE: Call it with Mavlink 2.0 as follows:
MAVLINK20=1 python test_.....py

NOTE: be sure to be using the latest dronekit. 
sudo pip uninstall dronekit
sudo pip uninstall pymavlink

cd dronekit-python
git pull

sudo python setup.py build
sudo python setup.py install

FIREBASE INTEGRATION:
-------------------
This system integrates with Firebase Realtime Database for remote mission dispatch and control.

Mission Flow:
1. Flutter app sends mission command with status 'PENDING' to Firebase
2. This script listens for PENDING commands and starts mission execution
3. Status updates: PENDING -> IN_PROGRESS -> COMPLETED/FAILED/ABORTED

Abort Handling:
- Flutter app can send ABORT_REQUESTED status at any time
- Firebase listener detects ABORT_REQUESTED in real-time
- Abort works even before mission starts or during execution
- On abort: switches to RTL mode and updates status to ABORTED

Status Management:
- PENDING: New mission received, ready to process
- IN_PROGRESS: Mission is executing
- COMPLETED: Mission finished successfully
- FAILED: Mission execution failed
- ABORTED: Mission was aborted (either by user or system)
- ABORT_REQUESTED: User requested abort (transient state)
- EXPIRED_STALE: Mission command was too old (>45s)

"""
import os
# LANDING_TARGET's position fields only exist in MAVLink 2. pymavlink picks the dialect
# version when it is first imported, so this must be set before any pymavlink import.
os.environ["MAVLINK20"] = "1"
import sys
import shutil
import glob

# Suppress Qt font directory warnings on Linux by dynamically creating the expected font folder if missing
try:
    import cv2
    cv2_dir = os.path.dirname(cv2.__file__)
    qt_fonts_dir = os.path.join(cv2_dir, "qt", "fonts")
    if not os.path.exists(qt_fonts_dir):
        os.makedirs(qt_fonts_dir, exist_ok=True)
        # Copy a standard system TrueType font to the directory
        system_font_paths = [
            "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
            "/usr/share/fonts/truetype/freefont/FreeSans.ttf",
            "/usr/share/fonts/truetype/liberation/LiberationSans-Regular.ttf",
        ]
        font_copied = False
        for font_path in system_font_paths:
            if os.path.exists(font_path):
                shutil.copy(font_path, os.path.join(qt_fonts_dir, os.path.basename(font_path)))
                font_copied = True
                break
        if not font_copied:
            found_fonts = glob.glob("/usr/share/fonts/**/*.ttf", recursive=True)
            if found_fonts:
                shutil.copy(found_fonts[0], os.path.join(qt_fonts_dir, os.path.basename(found_fonts[0])))
except Exception:
    pass

import time
import math
import argparse
import signal
import traceback
import glob
import threading
from os import path
from collections import deque  # For rolling stability buffer
from datetime import datetime
import queue
import subprocess
from typing import Optional, Tuple

from core.pymavlink_vehicle import MavlinkVehicle, VehicleMode, LocationGlobal, LocationGlobalRelative
from pymavlink import mavutil
import numpy as np
import cv2
import firebase_admin
from firebase_admin import credentials, db

# Setup path for local imports
sys.path.append(path.dirname(path.dirname(path.abspath(__file__))))
from opencv.lib_aruco_pose import *
from led_controller import DroneLEDController, DroneAlarmController
from fc_log_service import flight_recordings_dir, start_log_services
from core.mission_generator import DeliveryTemplate, LatLng
from servo_controller import ServoController
from rtsp_streamer import RTSPStreamer
from link_stats import LinkStats
from flight_hud import FlightHud
from quality_recorder import QualityRecorder
from pi_thermal import PiThermalMonitor
from core.config_manager import config_manager
from core import dock_weight

# Backoff configuration for Firebase reconnections
FIREBASE_INITIAL_BACKOFF = 5  # seconds
FIREBASE_MAX_BACKOFF = 300   # seconds
FIREBASE_BACKOFF_MULTIPLIER = 2

# Global cache for processed mission IDs to avoid duplicate handling
processed_mission_ids = set()
processed_mission_lock = threading.Lock()
MAX_MISSION_CACHE = 100  # keep recent IDs to avoid unbounded growth

# Helper function to format timestamp for debugging
def format_timestamp(timestamp_ms):
    """Convert milliseconds timestamp to readable format HH:MM:SS DD/MM/YY"""
    dt = datetime.fromtimestamp(timestamp_ms / 1000.0)
    return dt.strftime("%H:%M:%S %d/%m/%y")

# --- Configuration ---
DRONE_ID = "Victoris"
# Path to serviceAccountKey.json (Assuming it's in the same folder as this script or adjusted path)
# Since this script is in rpi_mission_manager/Precision-Land/src/, and key is in rpi_mission_manager/
# We need to point up two levels.
CREDENTIALS_PATH = os.path.join(path.dirname(path.dirname(path.dirname(path.abspath(__file__)))), "serviceAccountKey.json")
DATABASE_URL = "https://jech-flyt-default-rtdb.asia-southeast1.firebasedatabase.app"
TELEMETRY_INTERVAL_SEC = 5

# --- Firebase & Mission Logic ---
firebase_initialized = False
abort_event = threading.Event()  # Global abort flag to stop mission execution
active_mission_ref = None  # Reference to current mission command in Firebase
mission_active_event = threading.Event()  # Track if a mission is currently active (IN_PROGRESS)
drone_dry_weight = float(config_manager.get("DRONE_DRY_WEIGHT_KG", 8.5))  # Drone with battery, no parcel
use_dock = False  # Global config to bypass dock interlock when false
latest_battery_voltage = 0.0
latest_battery_current = 0.0
latest_battery_remaining = -1


# --------------------------------------------------
# -------------- VIDEO RECORDING (ARMED ONLY)
# --------------------------------------------------
class ArmedVideoRecorder:
    """
    Non-blocking recorder that starts when the vehicle arms and stops when it disarms.

    Design goals:
    - Never block the marker tracking loop or DroneKit callbacks
    - Reuse the already-open camera frames (provided by ArucoSingleTracker.last_frame)
    - If encoding falls behind, drop frames instead of building latency
    """

    def __init__(self, recordings_root_dir: str, drone_id: str):
        # Root folder where dated folders will be created (DDMMYYYY).
        self.recordings_root_dir = recordings_root_dir
        self.drone_id = drone_id

        self._armed = False
        self._stop_evt = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._q: "queue.Queue[np.ndarray]" = queue.Queue(maxsize=300)
        self._writer = None
        self._active_path = None

        # Tune with env vars if needed.
        self.target_fps = float(os.environ.get("PL_RECORD_FPS", "30"))
        if self.target_fps <= 0:
            self.target_fps = 30.0  # Fallback to default

    def is_active(self) -> bool:
        return bool(self._armed) and self._thread is not None and self._thread.is_alive()

    def start(self) -> None:
        """Start background writer thread (idempotent)."""
        if self.is_active():
            return
        os.makedirs(self.recordings_root_dir, exist_ok=True)
        self._armed = True
        self._stop_evt.clear()

        # Clear any stale frames so the file starts "now".
        try:
            while True:
                self._q.get_nowait()
        except queue.Empty:
            pass

        self._thread = threading.Thread(target=self._run, name="armed-video-recorder", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        """Request stop and close the writer (non-blocking)."""
        self._armed = False
        self._stop_evt.set()

    def submit(self, frame_bgr: np.ndarray) -> None:
        """
        Submit a frame for recording.
        Drops frames when the queue is full to avoid impacting other processes/threads.
        """
        if not self._armed or frame_bgr is None:
            return
        try:
            self._q.put_nowait(frame_bgr)
        except queue.Full:
            # Drop frame to keep the system real-time.
            pass

    def _open_writer(self, frame_shape: "Tuple[int, int, int]") -> None:
        h, w = int(frame_shape[0]), int(frame_shape[1])
        now = datetime.now()
        date_folder = now.strftime("%d%m%Y")   # DDMMYYYY
        time_folder = now.strftime("%H%M%S")   # HHMMSS (start time)

        # Create dated folder under Videos/Precision-Land
        target_dir = os.path.join(self.recordings_root_dir, date_folder)
        os.makedirs(target_dir, exist_ok=True)

        # Prefer mp4; fallback to avi if codec fails.
        mp4_path = os.path.join(target_dir, f"{self.drone_id}_{time_folder}.mp4")
        avi_path = os.path.join(target_dir, f"{self.drone_id}_{time_folder}.avi")

        fourcc_mp4 = cv2.VideoWriter_fourcc(*"mp4v")
        writer = cv2.VideoWriter(mp4_path, fourcc_mp4, self.target_fps, (w, h))
        if writer is None or not writer.isOpened():
            try:
                if writer is not None:
                    writer.release()
            except Exception:
                pass
            fourcc_avi = cv2.VideoWriter_fourcc(*"XVID")
            writer = cv2.VideoWriter(avi_path, fourcc_avi, self.target_fps, (w, h))
            self._active_path = avi_path
        else:
            self._active_path = mp4_path

        self._writer = writer
        print(f"[VIDEO] Recording started: {self._active_path}")

    def _close_writer(self) -> None:
        try:
            if self._writer is not None:
                self._writer.release()
        except Exception:
            pass
        self._writer = None
        if self._active_path:
            print(f"[VIDEO] Recording stopped: {self._active_path}")
        self._active_path = None

    def _run(self) -> None:
        """
        Writer loop:
        - Waits for the first frame to open the writer with the correct resolution
        - Writes frames with precise target FPS pacing until stop is requested
        """
        frame_delay = 1.0 / self.target_fps
        last_write_time = 0.0
        try:
            while not self._stop_evt.is_set():
                try:
                    frame = self._q.get(timeout=0.5)
                except queue.Empty:
                    continue

                if frame is None:
                    continue

                if self._writer is None:
                    self._open_writer(frame.shape)

                # Ensure strictly increasing/monotonic timestamps for FFmpeg
                now = time.time()
                elapsed = now - last_write_time
                if elapsed < frame_delay:
                    time.sleep(frame_delay - elapsed)

                try:
                    self._writer.write(frame)
                    last_write_time = time.time()
                except Exception as e:
                    print(f"[VIDEO] Write error: {e}")
        finally:
            self._close_writer()


class StreamCopyRecorder:
    """
    Records the live HUD stream to disk while armed without encoding the video again.

    The Pi 5 has no hardware video encoder, so ArmedVideoRecorder (a second software
    encoder next to the stream's) costs a lot of CPU and heat in flight. This recorder
    instead lets ffmpeg copy the already-compressed H.264 from MediaMTX into an MP4.
    The recording therefore looks exactly like the live stream, HUD included.

    Same interface as ArmedVideoRecorder (start / stop / submit / is_active / target_fps /
    _thread). submit() is a no-op and target_fps is 0, so the main loop sends it no frames.
    The MP4 is fragmented, so a power cut mid-flight still leaves a playable file.
    """

    def __init__(self, recordings_root_dir: str, drone_id: str, rtsp_url: str):
        self.recordings_root_dir = recordings_root_dir
        self.drone_id = drone_id
        self.rtsp_url = rtsp_url
        self.target_fps = 0.0
        self._armed = False
        self._stop_evt = threading.Event()
        self._thread: Optional[threading.Thread] = None

    def is_active(self) -> bool:
        return bool(self._armed) and self._thread is not None and self._thread.is_alive()

    def start(self) -> None:
        """Start recording in a background thread (idempotent, non-blocking)."""
        if self.is_active():
            return
        os.makedirs(self.recordings_root_dir, exist_ok=True)
        self._armed = True
        self._stop_evt.clear()
        self._thread = threading.Thread(target=self._run, name="armed-stream-recorder", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        """Request stop; the background thread finalises the file (non-blocking)."""
        self._armed = False
        self._stop_evt.set()

    def submit(self, frame_bgr: np.ndarray) -> None:
        """Frames are not needed: the stream is copied directly."""
        return

    def _new_path(self, part: int) -> str:
        now = datetime.now()
        target_dir = os.path.join(self.recordings_root_dir, now.strftime("%d%m%Y"))
        os.makedirs(target_dir, exist_ok=True)
        suffix = "" if part == 1 else f"_part{part}"
        return os.path.join(target_dir, f"{self.drone_id}_{now.strftime('%H%M%S')}{suffix}.mp4")

    def _run(self) -> None:
        part = 0
        while not self._stop_evt.is_set():
            part += 1
            path_out = self._new_path(part)
            cmd = [
                "ffmpeg", "-hide_banner", "-loglevel", "error", "-y",
                "-rtsp_transport", "tcp", "-i", self.rtsp_url,
                "-an", "-c:v", "copy",
                "-movflags", "+frag_keyframe+empty_moov+default_base_moof",
                "-f", "mp4", path_out,
            ]
            try:
                proc = subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.DEVNULL,
                                        stderr=subprocess.DEVNULL)
            except Exception as e:
                print(f"[VIDEO] Could not start stream recorder: {e}", flush=True)
                return
            print(f"[VIDEO] Recording started (stream copy): {path_out}", flush=True)
            # Wait for disarm, or for ffmpeg to end (stream restarted): then continue in a new part.
            while not self._stop_evt.is_set() and proc.poll() is None:
                self._stop_evt.wait(0.5)
            if proc.poll() is None:
                # 'q' makes ffmpeg finish the file cleanly; fall back to terminate/kill.
                try:
                    proc.stdin.write(b"q")
                    proc.stdin.flush()
                    proc.wait(timeout=5)
                except Exception:
                    try:
                        proc.terminate()
                        proc.wait(timeout=2)
                    except Exception:
                        proc.kill()
                print(f"[VIDEO] Recording stopped: {path_out}", flush=True)
            else:
                print(f"[VIDEO] Stream recorder ended (stream restart?); continuing in a new part", flush=True)
                self._stop_evt.wait(2.0)

def build_telemetry_payload():
    """Build the latest telemetry snapshot for Firebase consumers."""
    global drone_dry_weight
    loc = vehicle.location.global_relative_frame

    # Safe extraction of battery data
    batt_voltage = latest_battery_voltage
    batt_cur = latest_battery_current
    batt_remaining = latest_battery_remaining
    if vehicle.battery is not None:
        if vehicle.battery.voltage is not None:
            batt_voltage = float(vehicle.battery.voltage)
        if vehicle.battery.current is not None:
            batt_cur = float(vehicle.battery.current)
        if vehicle.battery.level is not None:
            batt_remaining = int(vehicle.battery.level)

    # Servo 15 carries the parcel weight only; both stay 0 while the dock is not reporting
    parcel = dock_weight.parcel_weight_kg(getattr(vehicle, 'servo_15_pwm', 0))
    cargo_weight = parcel or 0.0
    total_weight = 0.0 if parcel is None else drone_dry_weight + parcel

    payload = {
        'heading': float(vehicle.heading) if vehicle.heading is not None else 0.0,
        'mode': vehicle.mode.name if vehicle.mode is not None else 'UNKNOWN',
        'armed': bool(vehicle.armed) if vehicle is not None else False,
        'current_waypoint': int(getattr(vehicle, 'current_waypoint', 0)),
        'batteryVoltage': batt_voltage,
        'current': batt_cur,
        'updated_at': int(time.time() * 1000),
        'total_measured_weight': total_weight,
        'cargo_payload_weight': cargo_weight
    }


    # Add GPS coordinates if available, otherwise omit to avoid blocking other telemetry
    if loc is not None:
        if loc.lat is not None:
            payload['lat'] = float(loc.lat)
        if loc.lon is not None:
            payload['lng'] = float(loc.lon)
        if loc.alt is not None:
            payload['alt'] = float(loc.alt)

    if 'alt' not in payload:
        payload['alt'] = 0.0

    return payload

def telemetry_loop(cmd_ref):
    """
    Sends telemetry updates to Firebase while mission is active.
    Also listens for ABORT signals.
    Only sends GPS/telemetry data when mission status is IN_PROGRESS.
    Runs regardless of arming status once mission is uploaded.
    """
    print("[FIREBASE DEBUG] Starting Telemetry Loop...")
    mission_active_event.set()  # Mark mission as active when telemetry loop starts
    
    # Continue sending telemetry while mission is active (not just when armed)
    while mission_active_event.is_set() and not abort_event.is_set():
        # 1. Check for Abort (check both global flag and Firebase status)
        try:
            current_status = cmd_ref.child('status').get()
            # Silently check abort status to prevent log spam
            if current_status == 'ABORT_REQUESTED' or abort_event.is_set():
                print("[ABORT] Received Abort Request! Stopping Mission...")
                abort_event.set()
                mission_active_event.clear()  # Stop telemetry immediately
                # RTL in the air, LAND on the ground (RTL from the ground would climb first)
                if vehicle.armed:
                    abort_flight_mode()
                cmd_ref.update({
                    'status': 'ABORTED',
                    'aborted_at': int(time.time() * 1000)
                })
                buzz('MISSION_ABORTED')
                print("[ABORT] Mission aborted, returning to launch...")
                return
            
            # Only send telemetry if mission is IN_PROGRESS
            if current_status != 'IN_PROGRESS':
                print(f"[FIREBASE DEBUG] Mission status is '{current_status}', not IN_PROGRESS. Stopping telemetry.")
                mission_active_event.clear()
                time.sleep(2)
                continue
                
        except Exception as e:
            print(f"[FIREBASE DEBUG] Abort Check Error: {e}")

        # 2. Send Telemetry (only when mission is active)
        if mission_active_event.is_set():
            try:
                loc = vehicle.location.global_relative_frame
                telemetry = build_telemetry_payload()
                if telemetry is not None:
                    cmd_ref.child('telemetry').update(telemetry)
                else:
                    pass  # Location data not available, skip telemetry send silently
            except Exception as e:
                print(f"[FIREBASE DEBUG] Telemetry Error: {e}")
                traceback.print_exc()
            
        time.sleep(TELEMETRY_INTERVAL_SEC)
    
    mission_active_event.clear()  # Mark mission as inactive when loop exits
    print("[FIREBASE DEBUG] Telemetry loop ended")

def buzz(cue):
    """Play a buzzer cue (led_controller.BUZZER_CUES) if the alarm controller is running."""
    ctrl = globals().get('alarm_controller')
    if ctrl is not None:
        try:
            ctrl.play(cue)
        except Exception as e:
            print(f"[ALARM] Buzzer cue {cue} failed: {e}")


def _send_with_optional_mission_type(send_fn, *args):
    try:
        send_fn(*args, mavutil.mavlink.MAV_MISSION_TYPE_MISSION)
    except TypeError:
        send_fn(*args)

# MAVLink mission upload and verification is now handled internally and thread-safely by MavlinkVehicle.

def execute_mission_logic(mission_items, cmd_ref):
    """
    Executes the mission logic: uploads mission, sets mode, arms, and starts telemetry.
    Checks for abort requests throughout the process.
    """
    global drone_dry_weight, use_dock
    print("[FIREBASE] Uploading mission...")
    try:
        # Check for abort before starting
        if abort_event.is_set():
            print("[FIREBASE] [ABORT] Abort requested before mission upload. Cancelling...")
            return False
            
        for item in mission_items:
            if abort_event.is_set():
                print("[ABORT] Abort requested during mission upload. Cancelling...")
                return False
            print(
                f"[FIREBASE] Mission item {item.seq}: "
                f"cmd={item.command_id}, current={item.current}, frame={item.frame}, "
                f"lat={item.x}, lon={item.y}, alt={item.z}, "
                f"params=({item.param1}, {item.param2}, {item.param3}, {item.param4})"
            )

        # Upload the mission using robust pure PyMAVLink uploader
        vehicle.upload_mission(mission_items)
        print(f"[FIREBASE] Mission of {len(mission_items)} items Uploaded successfully!")
        
        # Start telemetry loop immediately after mission upload (regardless of arming status)
        # This allows tracking mission progress even before arming
        print("[FIREBASE] Starting telemetry transmission to Firebase...")
        telemetry_thread = threading.Thread(target=telemetry_loop, args=(cmd_ref,), name="TelemetryThread", daemon=True)
        telemetry_thread.start()
        
        # Check for abort before setting mode
        if abort_event.is_set():
            print("[FIREBASE] [ABORT] Abort requested after mission upload. Cancelling...")
            return False

        # --- Virtual Handshake Mux Interlock Protocol (Servo 15 / 16 Mux) ---
        if use_dock:
            # 1. Get a live parcel weight (the scale is tared with the empty drone on the dock)
            print("[HANDSHAKE] Reading the parcel weight from the Dock (Servo 15)...")
            weight_pwm = dock_weight.read_fresh_pwm(vehicle)

            # 2. Lock the handshake loop (Signal active flight state)
            print("[HANDSHAKE] Locking Dock weight flag (Servo 16 = 2000)...")
            vehicle.set_servo(16, 2000)
            time.sleep(1.0) # Allow Dock to detect lock and freeze Servo 15

            # 3. No reading, scale at its maximum, or parcel too heavy: do not take off
            max_parcel = float(config_manager.get("MAX_PARCEL_WEIGHT_KG", 3.5))
            blocked = dock_weight.takeoff_block_reason(weight_pwm, max_parcel)
            if blocked:
                print(f"[SAFETY] Takeoff REJECTED: {blocked}")
                cmd_ref.update({'status': 'FAILED', 'error': f'Takeoff blocked: {blocked}'})
                # Release the lock so Dock can update again
                buzz('MISSION_FAILED')
                vehicle.set_servo(16, 1000)
                return False

            cargo_weight = dock_weight.parcel_weight_kg(weight_pwm)
            total_weight = drone_dry_weight + cargo_weight
            print(f"[HANDSHAKE] Parcel: {cargo_weight:.2f} kg (limit {max_parcel:.2f}) | With drone: {total_weight:.2f} kg")

            # 4. Save weight details to Firebase command payload so it syncs to App telemetry
            cmd_ref.update({
                'payload/total_measured_weight': total_weight,
                'payload/cargo_payload_weight': cargo_weight
            })

            print("[SAFETY] Weight is safe. Proceeding to flight operations...")
        else:
            print("[HANDSHAKE] Use Dock option is DISABLED. Skipping scale handshake and weight validation.")

        # 7. Wait for Dock Home Release (Servo 7 >= 1500) if use_dock is active
        if use_dock:
            print("[HANDSHAKE] Waiting for Dock Home/Release state (Servo 7 >= 1500)...")
            dock_released = False
            start_wait_time = time.time()
            # Wait up to 35 seconds for homing/release sequence
            while time.time() - start_wait_time < 35.0:
                if abort_event.is_set():
                    print("[HANDSHAKE] [ABORT] Abort requested during dock release wait. Cancelling...")
                    vehicle.set_servo(16, 1000)
                    return False
                
                servo_7_pwm = getattr(vehicle, 'servo_7_pwm', 1000)
                if servo_7_pwm >= 1500:
                    print(f"[HANDSHAKE] Dock Home/Release CONFIRMED! (Servo 7 PWM: {servo_7_pwm} >= 1500)")
                    dock_released = True
                    break
                
                time.sleep(0.2) # check at 5Hz

            if not dock_released:
                print(f"[SAFETY] Takeoff REJECTED: Dock release timeout! Dock did not HOME/Release in time (Servo 7: {getattr(vehicle, 'servo_7_pwm', 1000)})")
                cmd_ref.update({
                    'status': 'FAILED',
                    'error': 'Takeoff blocked: Dock release timeout (Dock did not HOME/Release in time)'
                })
                buzz('MISSION_FAILED')
                vehicle.set_servo(16, 1000)
                return False

            # Add safety delay after home complete to let physical components settle
            print("[HANDSHAKE] Homing complete. Settling safety delay (2.0s)...")
            time.sleep(2.0)
        else:
            print("[HANDSHAKE] Use Dock option is DISABLED. Skipping Dock Home check.")

        print("[FIREBASE] Setting Mode to AUTO...")
        if not vehicle.set_mode("AUTO"):
            print(f"[FIREBASE] [ERROR] Flight controller refused AUTO (mode is {vehicle.mode.name}). Not arming.")
            return False

        
        # Check for abort before arming
        if abort_event.is_set():
            print("[FIREBASE] [ABORT] Abort requested before arming. Cancelling...")
            return False
        
        print("[FIREBASE] Arming...")
        vehicle.armed = True
        
        # Wait up to 5s for arming, checking for abort during wait
        for _ in range(5):
            if abort_event.is_set():
                print("[FIREBASE] [ABORT] Abort requested during arming wait. Switching to RTL...")
                abort_flight_mode()
                return False
            if vehicle.armed:
                break
            time.sleep(1)
            
        print(f"[FIREBASE] ARMED Status: {vehicle.armed}")
        
        # If arming failed, return False so the mission is flagged as FAILED
        if not vehicle.armed:
            print("[FIREBASE] [ERROR] Arming failed – cancelling mission execution.")
            return False

        # Final check for abort after arming wait
        if abort_event.is_set():
            print("[FIREBASE] [ABORT] Abort requested. Switching to RTL...")
            abort_flight_mode()
            return False

        # Live mission monitoring: wait for autonomous flight and RTL landing before completing
        print("[MISSION] Vehicle armed in AUTO mode. Live mission monitoring active...", flush=True)
        total_items = len(mission_items)
        has_taken_off = False
        last_logged_seq = -1
        mission_start_time = time.time()

        while not abort_event.is_set():
            if abort_event.is_set():
                print("[MISSION] Abort detected during flight. Exiting monitor loop.", flush=True)
                return False

            # The loop must always end: if the vehicle never leaves the ground (auto-disarm,
            # refused takeoff, overweight with the dock check off) report a failure.
            if not has_taken_off:
                waited = time.time() - mission_start_time
                if not vehicle.armed:
                    print(f"[MISSION] [ERROR] Vehicle disarmed before taking off ({waited:.0f}s after arming).", flush=True)
                    return False
                if waited > MISSION_TAKEOFF_TIMEOUT_S:
                    print(f"[MISSION] [ERROR] No takeoff within {MISSION_TAKEOFF_TIMEOUT_S:.0f}s. Landing.", flush=True)
                    abort_flight_mode()
                    return False
            elif time.time() - mission_start_time > MISSION_MAX_DURATION_S:
                print(f"[MISSION] [ERROR] Mission exceeded {MISSION_MAX_DURATION_S/60:.0f} min. Commanding return.", flush=True)
                abort_flight_mode()
                return False

            # Poll flight controller for active waypoint sequence
            try:
                vehicle._master.mav.mission_request_current_send(vehicle.target_system, vehicle.target_component)
            except Exception:
                pass

            cur_alt = getattr(getattr(vehicle.location, 'global_relative_frame', None), 'alt', 0.0)
            try:
                cur_alt = float(cur_alt) if cur_alt is not None else 0.0
            except Exception:
                cur_alt = 0.0

            cur_mode = getattr(getattr(vehicle, 'mode', None), 'name', 'UNKNOWN')
            cur_seq = int(getattr(vehicle, 'current_waypoint', 0))
            is_armed = bool(getattr(vehicle, 'armed', False))

            if cur_alt > 1.5:
                has_taken_off = True

            # Periodic progress log on waypoint transition
            if cur_seq != last_logged_seq:
                last_logged_seq = cur_seq
                print(f"[MISSION PROGRESS] Waypoint: {cur_seq}/{total_items - 1} | Mode: {cur_mode} | Alt: {cur_alt:.1f}m | Armed: {is_armed}", flush=True)

            # Completion Check:
            # Must have actually flown (taken off) first
            if has_taken_off:
                # ArduPilot native landing detection disarms motors automatically at base after DISARM_DELAY.
                # No script force-disarm is performed to prevent any risk of in-flight disarm.
                if not is_armed:
                    if cur_seq >= total_items - 2 or cur_mode == 'RTL':
                        print(f"[MISSION] Touchdown confirmed: vehicle safely disarmed by flight controller at base. Mission completed in {time.time()-mission_start_time:.1f}s!", flush=True)
                        return True
                    else:
                        print(f"[MISSION] Vehicle disarmed unexpectedly at waypoint {cur_seq}/{total_items - 1} before return. Exiting monitor loop.", flush=True)
                        return False

            time.sleep(1.0)

        if abort_event.is_set():
            print("[MISSION] Abort flag set. Exiting mission execution.", flush=True)
            return False

        return True
    except Exception as e:
        print(f"[FIREBASE] Mission Execution Error: {e}")
        traceback.print_exc()
        return False

def parse_and_normalize_timestamp(ts):
    """
    Parses and normalizes timestamp to milliseconds.
    Supports int, float, string, seconds, or milliseconds.
    Returns 0 if invalid or missing.
    """
    if not ts:
        return 0
    try:
        ts_val = float(ts)
        # If timestamp is in seconds (e.g. 10 digits < 1e11), convert to milliseconds
        if 0 < ts_val < 1e11:
            ts_val *= 1000.0
        return int(ts_val)
    except Exception:
        return 0

# Mission timing limits (seconds).
MISSION_TAKEOFF_TIMEOUT_S = 45.0     # armed in AUTO but still on the ground
MISSION_MAX_DURATION_S = 40 * 60.0   # longer than the ~27 min loaded hover endurance
# Remote TAKEOFF command altitude limits (metres).
CONTROL_TAKEOFF_MIN_M = 1.0
CONTROL_TAKEOFF_MAX_M = 60.0


def abort_flight_mode():
    """Stop the current flight safely.

    On the ground (or within 1 m of it) switch to LAND, which disarms; RTL from the ground
    would climb to RTL_ALT first. In the air, return home with RTL.
    """
    try:
        rel_alt = float(vehicle.location.global_relative_frame.alt or 0.0)
    except Exception:
        rel_alt = 0.0
    target = 'LAND' if rel_alt < 1.0 else 'RTL'
    try:
        if vehicle.set_mode(target):
            print(f"[ABORT] Vehicle mode set to {target} (alt {rel_alt:.1f} m)")
        else:
            print(f"[ABORT] [ERROR] Flight controller did not accept {target} (mode {vehicle.mode.name})")
    except Exception as e:
        print(f"[ABORT] Error setting {target} mode: {e}")


# Only one mission may run at a time. check_mission() takes this lock before starting a
# mission thread, and run_mission_thread() releases it when the thread ends.
mission_busy_lock = threading.Lock()


def run_mission_thread(command):
    try:
        _run_mission_thread(command)
    finally:
        mission_busy_lock.release()
        print("[FIREBASE DEBUG] Mission slot released.")


def _run_mission_thread(command):
    """
    Runs a mission in a separate thread. Handles mission execution and status updates.
    """
    global active_mission_ref
    cmd_id = command.get('id')
    raw_ts = command.get('timestamp', 0)
    timestamp = parse_and_normalize_timestamp(raw_ts)
    current_time = int(time.time() * 1000)
    time_diff = current_time - timestamp if timestamp > 0 else 9999999
    
    print(f"[FIREBASE DEBUG] ========== NEW MISSION RECEIVED ==========")
    buzz('MISSION_RECEIVED')
    print(f"[FIREBASE DEBUG] Mission ID: {cmd_id}")
    print(f"[FIREBASE DEBUG] Timestamp: {timestamp} ({format_timestamp(timestamp) if timestamp > 0 else 'N/A'})")
    print(f"[FIREBASE DEBUG] Current Time: {current_time} ({format_timestamp(current_time)})")
    print(f"[FIREBASE DEBUG] Age / Diff: {time_diff/1000:.1f} seconds")
    
    ref = db.reference(f'missions/{DRONE_ID}/active_command')
    active_mission_ref = ref
    mission_active_event.clear()  # Reset mission active flag
    
    # 1. Stale / Time-Skew Command Check (45 seconds = 45000 ms bidirectional)
    if timestamp <= 0 or abs(time_diff) > 45000:
        print(f"[FIREBASE DEBUG] [REJECT] Mission {cmd_id} is STALE/INVALID ({time_diff/1000:.1f}s diff). Ignoring.")
        mission_active_event.clear()
        ref.update({'status': 'EXPIRED_STALE', 'error': f'Command timestamp stale/invalid ({time_diff/1000:.1f}s)'})
        buzz('COMMAND_REJECTED')
        active_mission_ref = None
        return

    # 2. Check for abort before processing
    try:
        current_status = ref.child('status').get()
        print(f"[FIREBASE DEBUG] Current mission status in Firebase: {current_status}")
        if current_status == 'ABORT_REQUESTED':
            print(f"[FIREBASE DEBUG] [ABORT] Mission {cmd_id} was aborted before processing.")
            mission_active_event.clear()
            ref.update({'status': 'ABORTED', 'aborted_at': int(time.time() * 1000)})
            buzz('MISSION_ABORTED')
            active_mission_ref = None
            return
    except Exception as e:
        print(f"[FIREBASE DEBUG] Status check error: {e}")

    global drone_dry_weight, use_dock
    print(f"[FIREBASE DEBUG] [{threading.current_thread().name}] Processing Mission {cmd_id}")
    payload = command.get('payload', {})
    raw_dry_weight = payload.get('drone_dry_weight', payload.get('DRONE_DRY_WEIGHT', config_manager.get("DRONE_DRY_WEIGHT_KG", 8.5)))
    try:
        drone_dry_weight = float(raw_dry_weight)
    except (ValueError, TypeError):
        drone_dry_weight = 8.5

    raw_dock = payload.get('use_dock', payload.get('USE_DOCK', False))
    if isinstance(raw_dock, str):
        use_dock = raw_dock.strip().lower() in ['true', '1', 'yes']
    else:
        use_dock = bool(raw_dock)

    print(f"[FIREBASE DEBUG] Updated drone dry weight config to: {drone_dry_weight} kg")
    print(f"[FIREBASE DEBUG] Updated use_dock config to: {use_dock}")
    print(f"[FIREBASE DEBUG] Payload: {payload}")
    
    target_lat = payload.get('target_lat')
    target_lng = payload.get('target_lng')
    
    if target_lat is None or target_lng is None:
        print("[FIREBASE DEBUG] [ERROR] Invalid Target Location - missing lat/lng")
        mission_active_event.clear()
        ref.update({'status': 'FAILED', 'error': 'Invalid target location'})
        buzz('MISSION_FAILED')
        active_mission_ref = None
        return

    print(f"[FIREBASE DEBUG] Target Location: ({target_lat}, {target_lng})")
    
    # Generate Mission
    print("[FIREBASE DEBUG] Generating Mission...")
    try:
        template = DeliveryTemplate.get_default_template()
        # Get actual home location from vehicle
        if vehicle.location.global_frame.lat is not None:
            home_loc = LatLng(vehicle.location.global_frame.lat, vehicle.location.global_frame.lon)
            print(f"[FIREBASE DEBUG] Home Location: ({home_loc.latitude}, {home_loc.longitude})")
        else:
            home_loc = LatLng(0.0, 0.0)
            print("[FIREBASE DEBUG] [WARNING] Vehicle location not available, using (0,0)")
             
        target_loc = LatLng(target_lat, target_lng)
        
        mission_items = template.generate_mission(
            home_location=home_loc,
            delivery_location=target_loc,
            override_values=payload
        )
        print(f"[FIREBASE DEBUG] Mission generated with {len(mission_items)} waypoints")
    except Exception as e:
        print(f"[FIREBASE DEBUG] [ERROR] Mission generation error: {e}")
        import traceback
        traceback.print_exc()
        mission_active_event.clear()
        ref.update({'status': 'FAILED', 'error': str(e)})
        buzz('MISSION_FAILED')
        active_mission_ref = None
        return
    
    # An abort may have arrived while the mission was being prepared: do not overwrite it.
    if abort_event.is_set():
        print(f"[FIREBASE DEBUG] [ABORT] Mission {cmd_id} aborted before start.")
        ref.update({'status': 'ABORTED', 'aborted_at': int(time.time() * 1000)})
        buzz('MISSION_ABORTED')
        active_mission_ref = None
        return

    # Update status to IN_PROGRESS
    print("[FIREBASE DEBUG] Updating Firebase status to IN_PROGRESS...")
    ref.update({'status': 'IN_PROGRESS', 'started_at': int(time.time() * 1000)})
    buzz('MISSION_START')
    mission_active_event.set()  # Mark mission as active
    print("[FIREBASE DEBUG] Status updated to IN_PROGRESS")
    
    # Execute mission (this will check for abort internally)
    success = execute_mission_logic(mission_items, ref)

    # Check final status
    try:
        node_id = ref.child('id').get()
        final_status = ref.child('status').get()
        print(f"[FIREBASE DEBUG] Final mission status: {final_status}")
        if node_id is not None and str(node_id) != str(cmd_id):
            # The app replaced active_command with another (rejected) command while this
            # mission flew. Never overwrite that node with this mission's result.
            print(f"[FIREBASE DEBUG] active_command now holds {node_id}; not writing the result of {cmd_id} (success={success}).")
        elif final_status == 'ABORTED':
            print(f"[FIREBASE DEBUG] Mission {cmd_id} ended (ABORTED).")
            mission_active_event.clear()
            active_mission_ref = None
            return
        elif success:
            mission_active_event.clear()  # Stop telemetry when mission completes
            ref.update({
                'status': 'COMPLETED',
                'completed_at': int(time.time() * 1000)
            })
            print(f"[FIREBASE DEBUG] Mission {cmd_id} COMPLETED")
            buzz('MISSION_COMPLETE')
        else:
            mission_active_event.clear()  # Stop telemetry when mission fails
            ref.update({
                'status': 'FAILED',
                'failed_at': int(time.time() * 1000)
            })
            print(f"[FIREBASE DEBUG] Mission {cmd_id} FAILED")
            buzz('MISSION_FAILED')
    except Exception as e:
        print(f"[FIREBASE DEBUG] Status update error: {e}")
        traceback.print_exc()
    finally:
        mission_active_event.clear()
        active_mission_ref = None
        # Release the virtual interlock servo so the Dock can read scale again
        if use_dock:
            print("[HANDSHAKE] Resetting interlock (Servo 16 = 1000)...")
            try:
                vehicle.set_servo(16, 1000)
            except Exception as e:
                print(f"[HANDSHAKE] Error releasing interlock: {e}")
        print("[FIREBASE DEBUG] ========== MISSION ENDED ==========")


# Track the last successfully processed command and its status to prevent log spam and duplicate trigger loops
last_processed_cmd_id = None
last_processed_status = None

def check_mission(command):
    """
    Checks incoming Firebase commands and handles them appropriately.
    Handles PENDING missions and ABORT_REQUESTED status changes.
    """
    global active_mission_ref, processed_mission_ids, processed_mission_lock
    global last_processed_cmd_id, last_processed_status

    if not command or not isinstance(command, dict):
        return

    status = command.get('status')
    if not status:
        return

    cmd_id = command.get('id')

    # Deduplicate based on command ID and Status to prevent duplicate trigger loops
    with processed_mission_lock:
        if cmd_id == last_processed_cmd_id and status == last_processed_status:
            return
        last_processed_cmd_id = cmd_id
        last_processed_status = status

    # Handle new PENDING missions
    if status == 'PENDING':
        # Verify this mission ID hasn't been processed yet to prevent duplicate trigger loops
        with processed_mission_lock:
            if cmd_id in processed_mission_ids:
                return
            processed_mission_ids.add(cmd_id)
            if len(processed_mission_ids) > MAX_MISSION_CACHE:
                try:
                    # Pop the oldest item to keep memory bounded
                    processed_mission_ids.remove(next(iter(processed_mission_ids)))
                except Exception:
                    pass

        sender = command.get('sender_email', 'Unknown')
        print(f"[FIREBASE] Received PENDING Mission from {sender} (ID: {cmd_id})")

        # Refuse a new mission while one is running or the vehicle is armed. Starting one
        # would upload a new mission mid-air and clear a pending abort.
        try:
            is_armed = bool(vehicle.armed)
        except Exception:
            is_armed = True
        busy_reason = None
        thermal_reason = pi_thermal.mission_block_reason() if pi_thermal is not None else None
        if is_armed:
            busy_reason = 'vehicle is armed'
        elif thermal_reason:
            busy_reason = thermal_reason
        elif not mission_busy_lock.acquire(blocking=False):
            busy_reason = 'another mission is still running'
        if busy_reason:
            print(f"[FIREBASE] [REJECT] Mission {cmd_id} refused: {busy_reason}.")
            buzz('COMMAND_REJECTED')
            try:
                db.reference(f'missions/{DRONE_ID}/active_command').update({
                    'status': 'FAILED',
                    'error': f'Rejected: {busy_reason}',
                    'failed_at': int(time.time() * 1000),
                })
            except Exception as e:
                print(f"[FIREBASE] Could not write rejection for {cmd_id}: {e}")
            return

        # Reset abort flag and mission active flag for the new mission (slot is ours now)
        abort_event.clear()
        mission_active_event.clear()
        try:
            t = threading.Thread(target=run_mission_thread, args=(command,), name="MissionThread", daemon=True)
            t.start()
        except Exception:
            mission_busy_lock.release()
            raise
        print(f"[FIREBASE] Mission thread started: {t.name}")
        return

    # Handle abort requests (can come at any time)
    elif status == 'ABORT_REQUESTED':
        # Check if the vehicle is armed to allow abort safety overrides
        is_armed = False
        try:
            is_armed = vehicle.armed
        except Exception as e:
            print(f"[FIREBASE] Could not check vehicle armed state: {e}")

        # A mission that is still preparing (upload, dock handshake) holds the busy lock
        # before mission_active_event is set; an abort then must not be dropped.
        if not mission_active_event.is_set() and not mission_busy_lock.locked() and not is_armed:
            return

        print("[FIREBASE] [ABORT] Abort request received from Firebase!")
        abort_event.set()
        mission_active_event.clear()  # Stop sending telemetry immediately
        
        # Update active command status to ABORTED in Firebase
        ref_to_update = active_mission_ref or db.reference(f'missions/{DRONE_ID}/active_command')
        try:
            ref_to_update.update({
                'status': 'ABORTED',
                'aborted_at': int(time.time() * 1000)
            })
            print("[FIREBASE] Updated active mission status to ABORTED")
            buzz('MISSION_ABORTED')
        except Exception as e:
            print(f"[FIREBASE] Error updating abort status: {e}")

        # RTL in the air, LAND on the ground (RTL from the ground would climb first).
        # A disarmed vehicle needs no mode change: the abort flag stops the mission thread.
        if vehicle.armed:
            print("[FIREBASE] [ABORT] Stopping the flight...")
            abort_flight_mode()
        return

    else:
        # Silently ignore intermediate and final statuses (IN_PROGRESS, COMPLETED, FAILED, ABORTED)
        # to avoid log clutter
        return

def firebase_listener_thread():
    """
    Firebase listener thread that connects to Firebase and listens for mission commands.
    Handles both initial state and real-time updates.
    """
    global firebase_initialized
    print("[FIREBASE DEBUG] Attempting to connect to Firebase (Background Thread)...")
    start_time = time.time()
    
    # Pre-flight checks
    print(f"[FIREBASE DEBUG] [CHECK] Verifying service account key exists: {CREDENTIALS_PATH}")
    if not os.path.exists(CREDENTIALS_PATH):
        print(f"[FIREBASE DEBUG] [ERROR] Service account key NOT FOUND at: {CREDENTIALS_PATH}")
        print("[FIREBASE DEBUG] [ERROR] Cannot initialize Firebase without credentials!")
        return
    else:
        file_size = os.path.getsize(CREDENTIALS_PATH)
        print(f"[FIREBASE DEBUG] [CHECK] Service account key found ({file_size} bytes)")
    
    initial_command_fetch_started = False
    backoff = FIREBASE_INITIAL_BACKOFF  # seconds

    while True:
        try:
            if not firebase_admin._apps:
                print(f"[FIREBASE DEBUG] [TIMING] Starting Firebase initialization... (elapsed: {time.time() - start_time:.1f}s)")
                print(f"[FIREBASE DEBUG] [TIMING] Loading credentials from: {CREDENTIALS_PATH}")
                cred_start = time.time()
                cred = credentials.Certificate(CREDENTIALS_PATH)
                print(f"[FIREBASE DEBUG] [TIMING] Credentials loaded in {time.time() - cred_start:.2f}s")
                
                print(f"[FIREBASE DEBUG] [TIMING] Initializing Firebase app with database: {DATABASE_URL}")
                init_start = time.time()
                
                # Set timeout for Firebase operations to fail faster if network is bad
                # This prevents hanging for too long on bad connections
                options = {
                    'databaseURL': DATABASE_URL,
                    'httpTimeout': 30.0  # 30 second timeout for HTTP operations
                }
                firebase_admin.initialize_app(cred, options)
                print(f"[FIREBASE DEBUG] [TIMING] Firebase app initialized in {time.time() - init_start:.2f}s")
                print(f"[FIREBASE DEBUG] [OK] Firebase Connected! (Total time: {time.time() - start_time:.1f}s)")
                print(f"[FIREBASE DEBUG] Database URL: {DATABASE_URL}")
                print(f"[FIREBASE DEBUG] Drone ID: {DRONE_ID}")
                firebase_initialized = True
            
            print(f"[FIREBASE DEBUG] [TIMING] Getting database reference...")
            ref_start = time.time()
            ref = db.reference(f'missions/{DRONE_ID}/active_command')
            print(f"[FIREBASE DEBUG] [TIMING] Database reference obtained in {time.time() - ref_start:.2f}s")
            print(f"[FIREBASE DEBUG] Listening to path: missions/{DRONE_ID}/active_command")
            
            # Listen for real-time updates FIRST (don't wait for initial fetch)
            def on_firebase_event(event):
                """Handle Firebase real-time events"""
                try:
                    # Ignore any telemetry updates to prevent infinite event loop playback and log spam
                    if event.path and (event.path.startswith('/telemetry') or event.path.startswith('/status/telemetry')):
                        return

                    # Pull the full command dictionary to ensure clean and complete structure
                    command_data = ref.get()
                    if not command_data or not isinstance(command_data, dict):
                        return

                    check_mission(command_data)
                except Exception as e:
                    print(f"[FIREBASE] Firebase event handler error: {e}")
                    traceback.print_exc()
            
            print(f"[FIREBASE DEBUG] [TIMING] Setting up Firebase listener...")
            print("[FIREBASE DEBUG] System is fully operational! ArUco tracking works!")

            # Fetch initial command in background (don't block the main listener)
            def fetch_initial_command():
                try:
                    print(f"[FIREBASE] Fetching initial command from Firebase...")
                    initial_command = ref.get()
                    if initial_command and isinstance(initial_command, dict):
                        initial_status = initial_command.get('status')
                        # Only process PENDING commands on startup
                        if initial_status == 'PENDING':
                            print("[FIREBASE] Processing PENDING command found on startup...")
                            check_mission(initial_command)
                except Exception as e:
                    print(f"[FIREBASE] Error fetching initial command: {e}")
            
            # Start initial fetch in background thread so it doesn't block
            if not initial_command_fetch_started:
                initial_fetch_thread = threading.Thread(target=fetch_initial_command, name="InitialFetchThread", daemon=True)
                initial_fetch_thread.start()
                initial_command_fetch_started = True

            listener_start = time.time()
            ref.listen(on_firebase_event)
            print("[FIREBASE] [OK] Firebase Listener Active - Listening for commands and abort requests...")
            print("[FIREBASE] READY! System can now receive missions from app!")
            print(f"[FIREBASE] [TIMING] Total Firebase setup time: {time.time() - start_time:.1f}s")
            
            # Since listen() returns a registration and runs SSE on background threads,
            # block this listener setup thread indefinitely to avoid loop re-registration.
            connection_blocker = threading.Event()
            connection_blocker.wait()
            
        except Exception as e:
            print(f"[FIREBASE DEBUG] Firebase listener/connection failed: {e}. Retrying in {backoff}s...")
            print(f"[FIREBASE DEBUG] [TIMING] Failed at {time.time() - start_time:.1f}s")
            if os.environ.get("JECH_FIREBASE_TRACEBACK", "0") == "1":
                traceback.print_exc()
            time.sleep(backoff)
            backoff = min(backoff * FIREBASE_BACKOFF_MULTIPLIER, FIREBASE_MAX_BACKOFF)

def status_publisher_thread():
    """
    Publishes always-on drone state to Firebase every 5s, regardless of mission status.
    The dashboard uses this for remote map updates even when there is no active mission.
    """
    print("[FIREBASE] Waiting for Firebase initialization...")
    while not firebase_initialized:
        time.sleep(2)
    status_ref = db.reference(f'missions/{DRONE_ID}/status')
    print(f"[FIREBASE] [OK] Status publisher started - writing to missions/{DRONE_ID}/status")
    while True:
        try:
            current_time = int(time.time() * 1000)
            status_payload = {
                'last_seen': current_time,
            }
            telemetry = build_telemetry_payload()
            if telemetry is not None:
                status_payload['telemetry'] = telemetry
            if pi_thermal is not None:
                status_payload.update(pi_thermal.status_payload())

            status_ref.update(status_payload)
            # Silent publisher on success to prevent terminal log spam
        except Exception as e:
            print(f"[FIREBASE] [STATUS] Write failed (no internet?): {e}")
        time.sleep(TELEMETRY_INTERVAL_SEC)


# Control Command Handling (Remote ARM / TAKEOFF / MODE_CHANGE)
ALLOWED_MODES = {'LAND', 'RTL', 'AUTO', 'GUIDED', 'BRAKE'}

# Track processed control command IDs to prevent duplicate trigger loops
processed_control_ids = set()
processed_control_lock = threading.Lock()

def handle_control_command(command):
    """
    Executes a remote control command received from Firebase.
    Supported types: ARM, TAKEOFF, MODE_CHANGE
    Includes strict 15-second bidirectional time failsafe & deduplication guard.
    """
    if not command or not isinstance(command, dict):
        return

    ctrl_ref = db.reference(f'missions/{DRONE_ID}/control_command')
    status = command.get('status')
    cmd_type = command.get('type')
    cmd_id = str(command.get('id', command.get('command_id', command.get('timestamp', ''))))

    # Only process PENDING commands
    if status != 'PENDING':
        return

    # Deduplication Guard
    if cmd_id:
        with processed_control_lock:
            if cmd_id in processed_control_ids:
                return
            processed_control_ids.add(cmd_id)
            if len(processed_control_ids) > 50:
                try:
                    processed_control_ids.remove(next(iter(processed_control_ids)))
                except Exception:
                    pass

    raw_ts = command.get('timestamp', 0)
    timestamp = parse_and_normalize_timestamp(raw_ts)
    current_time = int(time.time() * 1000)
    time_diff = current_time - timestamp if timestamp > 0 else 9999999

    # STRICT 15-SECOND BIDIRECTIONAL TIME FAILSAFE
    # Checks if command is missing a timestamp, older than 15s, or sent in the future relative to RPi clock (> 15s skew)
    if timestamp <= 0 or abs(time_diff) > 15000:
        age_str = f"{time_diff/1000:.1f}s" if timestamp > 0 else "MISSING/INVALID"
        print(f"\n[CONTROL FAILSAFE] ==========================================")
        print(f"[CONTROL FAILSAFE] [REJECTED] CONTROL COMMAND '{cmd_type}' IS STALE OR HAS INVALID TIMESTAMP!")
        print(f"[CONTROL FAILSAFE] App Timestamp: {timestamp} ({format_timestamp(timestamp) if timestamp > 0 else 'N/A'})")
        print(f"[CONTROL FAILSAFE] RPi Current Time: {current_time} ({format_timestamp(current_time)})")
        print(f"[CONTROL FAILSAFE] Time Difference: {age_str} (Allowed limit: ±15.0s)")
        print(f"[CONTROL FAILSAFE] REJECTING & MARKING 'EXPIRED_STALE' IN FIREBASE!")
        print(f"[CONTROL FAILSAFE] ==========================================\n")
        try:
            ctrl_ref.update({'status': 'EXPIRED_STALE', 'error': f'Command timestamp stale/invalid ({age_str})'})
            buzz('COMMAND_REJECTED')
        except Exception as e:
            print(f"[CONTROL FAILSAFE] Error updating Firebase status: {e}")
        return

    print(f"[CONTROL] ========== CONTROL COMMAND ==========")
    print(f"[CONTROL] Type: {cmd_type}")
    print(f"[CONTROL] Timestamp: {timestamp} ({format_timestamp(timestamp)})")
    print(f"[CONTROL] Time Diff: {time_diff/1000:.1f}s")

    def _fail(reason):
        print(f"[CONTROL] [REJECTED] {cmd_type}: {reason}")
        ctrl_ref.update({'status': 'FAILED', 'error': reason})
        buzz('COMMAND_REJECTED')

    try:
        # Remote ARM/TAKEOFF must never interfere with a delivery mission: they skip the
        # dock weight check and, with AUTO_OPTIONS allowing arm-in-AUTO, an ARM in AUTO
        # would launch whatever mission is loaded on the flight controller.
        mission_running = mission_busy_lock.locked() or mission_active_event.is_set()
        if cmd_type in ('ARM', 'TAKEOFF') and mission_running:
            _fail('A delivery mission is in progress')
            return

        if cmd_type == 'ARM':
            current_mode = getattr(vehicle.mode, 'name', '')
            if current_mode == 'AUTO':
                _fail('Refusing to arm in AUTO (it would start the loaded mission). Switch to GUIDED first.')
                return
            print(f"[CONTROL] Arming vehicle in {current_mode}...")
            if vehicle.arm(timeout=5.0):
                print("[CONTROL] [OK] Vehicle ARMED")
                ctrl_ref.update({'status': 'EXECUTED'})
                buzz('COMMAND_OK')
            else:
                _fail('Arming refused or timed out (check pre-arm messages)')

        elif cmd_type == 'TAKEOFF':
            # Validate the altitude before touching the mode or arming.
            try:
                altitude = float(command.get('altitude', 5.0))
            except (TypeError, ValueError):
                _fail(f"Invalid takeoff altitude: {command.get('altitude')!r}")
                return
            if not math.isfinite(altitude) or not (CONTROL_TAKEOFF_MIN_M <= altitude <= CONTROL_TAKEOFF_MAX_M):
                _fail(f'Takeoff altitude {altitude} m outside {CONTROL_TAKEOFF_MIN_M}-{CONTROL_TAKEOFF_MAX_M} m')
                return
            print(f"[CONTROL] Takeoff to {altitude}m...")
            if not vehicle.set_mode("GUIDED"):
                _fail('Could not switch to GUIDED')
                return
            if not vehicle.armed and not vehicle.arm(timeout=5.0):
                _fail('Could not arm')
                return
            vehicle.simple_takeoff(altitude)
            print(f"[CONTROL] [OK] Takeoff command sent (alt={altitude}m)")
            ctrl_ref.update({'status': 'EXECUTED'})
            buzz('COMMAND_OK')

        elif cmd_type == 'MODE_CHANGE':
            mode = command.get('mode', '')
            if mode not in ALLOWED_MODES:
                print(f"[CONTROL] [FAIL] Mode '{mode}' not allowed. Allowed: {ALLOWED_MODES}")
                ctrl_ref.update({'status': 'FAILED', 'error': f'Mode {mode} not allowed'})
                buzz('COMMAND_REJECTED')
                return
            print(f"[CONTROL] Changing mode to {mode}...")
            if vehicle.set_mode(mode):
                print(f"[CONTROL] [OK] Mode is now: {vehicle.mode.name}")
                ctrl_ref.update({'status': 'EXECUTED'})
                buzz('COMMAND_OK')
            else:
                _fail(f'Flight controller did not switch to {mode} (now {vehicle.mode.name})')

        else:
            print(f"[CONTROL] [FAIL] Unknown command type: {cmd_type}")
            ctrl_ref.update({'status': 'FAILED', 'error': f'Unknown type: {cmd_type}'})
            buzz('COMMAND_REJECTED')

    except Exception as e:
        print(f"[CONTROL] [ERROR] {e}")
        traceback.print_exc()
        try:
            ctrl_ref.update({'status': 'FAILED', 'error': str(e)})
        except Exception:
            pass
        buzz('COMMAND_REJECTED')

    print(f"[CONTROL] ========== COMMAND END ==========")


def control_command_listener_thread():
    """
    Listens for remote control commands (ARM, TAKEOFF, MODE_CHANGE) from Firebase.
    Runs after Firebase is initialized.
    """
    print("[CONTROL] Waiting for Firebase initialization...")
    while not firebase_initialized:
        time.sleep(2)

    print(f"[CONTROL] Setting up listener on missions/{DRONE_ID}/control_command")
    ctrl_ref = db.reference(f'missions/{DRONE_ID}/control_command')

    def on_control_event(event):
        try:
            print(f"[CONTROL] Firebase event - path: {event.path}, data: {event.data}")
            # Pull full command object from Firebase to ensure completeness
            cmd_data = ctrl_ref.get()
            if cmd_data and isinstance(cmd_data, dict):
                handle_control_command(cmd_data)
        except Exception as e:
            print(f"[CONTROL] Event handler error: {e}")
            traceback.print_exc()

    ctrl_ref.listen(on_control_event)
    print("[CONTROL] [OK] Control command listener active")


def init_firebase_listener():
    # Start the connection logic in a separate thread so it NEVER blocks the main script
    # Main script (ArUco tracking, vehicle connection) starts immediately
    t = threading.Thread(target=firebase_listener_thread, name="FirebaseConnectionThread", daemon=True)
    t.start()
    print("[FIREBASE DEBUG] Firebase connection started in background (non-blocking)")
    print("[FIREBASE DEBUG] Main script will continue while Firebase connects...")
    # Start always-on status publishing so the app can keep the map updated remotely.
    h = threading.Thread(target=status_publisher_thread, name="DroneStatusPublisher", daemon=True)
    h.start()
    # Start control command listener for remote ARM/TAKEOFF/MODE_CHANGE
    c = threading.Thread(target=control_command_listener_thread, name="ControlCommandListener", daemon=True)
    c.start()




def resolve_vehicle_connection_path(manual_path=None):
    """Pick a stable /dev/serial/by-id path: Prolific USB-serial (telemetry) first, then Pixhawk."""
    if manual_path:
        return manual_path

    by_id_candidates = []
    # Drone telemetry on Prolific USB–Serial (e.g. usb-Prolific_Technology_Inc._USB-Serial_Controller_*-if00-port0)
    by_id_candidates.extend(sorted(glob.glob("/dev/serial/by-id/*Prolific*if00*")))
    by_id_candidates.extend(sorted(glob.glob("/dev/serial/by-id/*Prolific*")))
    by_id_candidates.extend(sorted(glob.glob("/dev/serial/by-id/*ArduPilot*if00")))
    by_id_candidates.extend(sorted(glob.glob("/dev/serial/by-id/*Pixhawk*if00")))
    by_id_candidates.extend(sorted(glob.glob("/dev/serial/by-id/*ArduPilot*")))
    by_id_candidates.extend(sorted(glob.glob("/dev/serial/by-id/*Pixhawk*")))

    seen = set()
    for candidate in by_id_candidates:
        if candidate in seen:
            continue
        seen.add(candidate)
        if os.path.exists(candidate):
            return candidate

    # Prolific adapters usually enumerate as ttyUSB*; ACM is native Pixhawk USB.
    fallback_candidates = ["/dev/ttyUSB0", "/dev/ttyACM0"]
    for candidate in fallback_candidates:
        if os.path.exists(candidate):
            return candidate

    return "/dev/ttyUSB0"


parser = argparse.ArgumentParser()
parser.add_argument('--connect', default = os.environ.get('JECH_MAVLINK_CONNECT', 'udpin:127.0.0.1:14555'), help="Vehicle connection path. Defaults to udpin:127.0.0.1:14555 from MAVLink router, or direct udpout:192.168.144.14:14551.")
parser.add_argument('--baud', type=int, default=int(os.environ.get("JECH_MAVLINK_BAUD", "921600")), help="Vehicle serial baud rate. Default: %(default)s")
parser.add_argument('--servo-port', default=None, help="Serial port for ST3215 and SC09 servos. Defaults to JECH_SERVO_PORT, then auto-detects common RPi serial devices.")
parser.add_argument('--no-video', action='store_true', help="Disable the camera window (OpenCV window) for headless running.")
parser.add_argument('--no-record', action='store_true', help="Disable automatic video recording during armed state.")
parser.add_argument('--no-servo', action='store_true', help="Disable servo controller initialization and monitoring.")
parser.add_argument('--no-camera', action='store_true', help="Disable camera and vision tracking system entirely.")
parser.add_argument('--resolution', default=str(config_manager.get("CAM_RESOLUTION", "1280x720")), help="Camera resolution WxH. Default: CAM_RESOLUTION from codebase params (%(default)s).")
parser.add_argument('--fps', type=int, default=int(config_manager.get("CAM_FPS", 30)), help="Camera target FPS. Default: CAM_FPS from codebase params (%(default)s). The Raspberry Pi AI Camera (IMX500) runs at up to 30 FPS (10 FPS at full 4056x3040).")
parser.add_argument('--focus', default=os.environ.get('JECH_FOCUS_MODE', 'auto'), choices=['auto', 'continuous', 'manual', 'fixed', 'infinity'], help="Focus mode for 64MP camera: 'auto' (continuous with initial sweep), 'manual'/'fixed' (hyperfocal lock), 'infinity'.")
parser.add_argument('--lens-pos', type=float, default=float(os.environ.get('JECH_LENS_POSITION', '0.5')), help="Manual lens position in dioptres (0.0=infinity, 0.5=2m hyperfocal, 1.0=1m). Default: 0.5.")
parser.add_argument('--vflip', dest='vflip', action='store_true', default=bool(config_manager.get("CAM_VFLIP", False)), help="Flip the camera picture top-to-bottom. Default: CAM_VFLIP (%(default)s). The camera is mounted normally: no flip is needed.")
parser.add_argument('--no-vflip', dest='vflip', action='store_false', help="No top-to-bottom flip.")
parser.add_argument('--hflip', dest='hflip', action='store_true', default=bool(config_manager.get("CAM_HFLIP", False)), help="Flip the camera picture left-to-right. Default: CAM_HFLIP (%(default)s).")
parser.add_argument('--no-hflip', dest='hflip', action='store_false', help="No left-to-right flip.")
args = parser.parse_args()

if args.no_camera:
    args.no_record = True
    args.no_video = True
args.connect = resolve_vehicle_connection_path(args.connect)

# Parse camera resolution
try:
    _w, _h = map(int, args.resolution.split('x'))
    camera_resolution = [_w, _h]
except Exception:
    camera_resolution = [1280, 720]

def handle_signal(signum, frame):
    print("\n[SYSTEM] Termination signal received. Exiting cleanly...")
    try:
        if 'fc_log_service' in globals() and fc_log_service is not None:
            print("[SYSTEM] Stopping log service...")
            try:
                fc_log_service.stop()
            except Exception as e:
                print(f"[SYSTEM] Error stopping log service: {e}")
    except Exception:
        pass
    try:
        if 'vehicle' in globals() and vehicle is not None:
            print("[SYSTEM] Closing vehicle connection...")
            vehicle.close()
    except Exception as e:
        print(f"[SYSTEM] Error closing vehicle: {e}")
    try:
        if 'aruco_tracker' in globals() and aruco_tracker is not None:
            print("[SYSTEM] Releasing camera...")
            aruco_tracker.stop()
    except Exception as e:
        print(f"[SYSTEM] Error releasing camera: {e}")
    # os._exit skips every finally/atexit, so release outputs explicitly: a GPIO left high
    # keeps the buzzer sounding, and an unclosed recording is an unreadable video file.
    try:
        if 'video_recorder' in globals() and video_recorder is not None:
            print("[SYSTEM] Finalising video recording...")
            video_recorder.stop()
            rec_thread = getattr(video_recorder, '_thread', None)
            if rec_thread is not None:
                rec_thread.join(timeout=3.0)
    except Exception as e:
        print(f"[SYSTEM] Error stopping video recorder: {e}")
    for name in ('alarm_controller', 'led_controller'):
        try:
            ctrl = globals().get(name)
            if ctrl is not None:
                ctrl.stop()
        except Exception as e:
            print(f"[SYSTEM] Error stopping {name}: {e}")
    try:
        cv2.destroyAllWindows()
    except Exception:
        pass
    print("[SYSTEM] Exiting now.")
    os._exit(0)

signal.signal(signal.SIGINT, handle_signal)
signal.signal(signal.SIGTERM, handle_signal)

#--------------------------------------------------
#-------------- FUNCTIONS  
#--------------------------------------------------     
# Define function to send landing_target mavlink message for mavlink based precision landing
# Pure 3D Body Position Mode (MAV_FRAME_BODY_FRD, position_valid = 1, angles = 0.0)
# http://mavlink.org/messages/common#LANDING_TARGET
def send_land_message_v2(x_m=0.0, y_m=0.0, z_m=0.0, dist_m=0.0, x_rad=0.0, y_rad=0.0, time_usec=0, target_num=0):
    try:
        # MAVLink 2 LANDING_TARGET: 14 fields with position_valid=1
        pos_valid = 1 if (abs(x_m) > 0.0001 or abs(y_m) > 0.0001 or abs(z_m) > 0.0001) else 0
        msg = vehicle.message_factory.landing_target_encode(
            int(time_usec),                          # time target data was processed
            int(target_num),                         # target num, not used
            int(mavutil.mavlink.MAV_FRAME_BODY_FRD), # frame: Forward-Right-Down
            float(x_rad),                            # 0.0 in pure 3D mode
            float(y_rad),                            # 0.0 in pure 3D mode
            float(dist_m),                           # total distance to target (meters)
            0.0,                                     # Target x-axis size, in radians
            0.0,                                     # Target y-axis size, in radians
            float(x_m),                              # x position in body frame (forward, m)
            float(y_m),                              # y position in body frame (right, m)
            float(z_m),                              # z position in body frame (down, m)
            (1.0, 0.0, 0.0, 0.0),                    # orientation quaternion
            int(2),                                  # type of landing target: 2 = Fiducial marker
            int(pos_valid),                          # position_valid: 1 for 3D body coordinates
        )
    except TypeError as e:
        # A MAVLink 1 dialect has no x/y/z/position_valid fields. Sending a v1 message would
        # tell ArduPilot the target is straight below, so refuse instead of degrading silently.
        raise RuntimeError("LANDING_TARGET needs MAVLink 2 (set MAVLINK20=1 before importing pymavlink)") from e
    vehicle.send_mavlink(msg)


# Define function to send distance_message mavlink message for mavlink based rangefinder, must be >10hz
# http://mavlink.org/messages/common#DISTANCE_SENSOR
def send_distance_message( dist):
    msg = vehicle.message_factory.distance_sensor_encode(
        0,          # time since system boot, not used
        1,          # min distance cm
        10000,      # max distance cm
        dist,       # current distance, must be int
        0,          # type = laser?
        0,          # onboard id, not used
        mavutil.mavlink.MAV_SENSOR_ROTATION_PITCH_270, # must be set to MAV_SENSOR_ROTATION_PITCH_270 for mavlink rangefinder, represents downward facing
        0           # covariance, not used
    )
    vehicle.send_mavlink(msg)     

# ----------------------------------------------------------------------
# CAMERA MOUNT GEOMETRY & PITCH ROTATION (default 0°: camera looks straight down)
# ----------------------------------------------------------------------
# Camera is pitched forward by CAM_TILT_PITCH_DEG (degrees from nadir towards the nose; 0 = straight down)
# Lever-arm offsets (CAM_OFFSET_FORWARD_CM) are kept at 0.0 here because ArduPilot
# parameter PLND_CAM_POS_X handles vehicle CG lever-arm offset (avoiding double compensation).
CAM_TILT_PITCH_DEG = float(os.environ.get("JECH_CAM_TILT_PITCH_DEG", "0.0"))
CAM_OFFSET_FORWARD_CM = float(os.environ.get("JECH_CAM_OFFSET_FORWARD_CM", "0.0"))
CAM_OFFSET_RIGHT_CM = float(os.environ.get("JECH_CAM_OFFSET_RIGHT_CM", "0.0"))
CAM_OFFSET_DOWN_CM = float(os.environ.get("JECH_CAM_OFFSET_DOWN_CM", "0.0"))

_TILT_RAD = math.radians(CAM_TILT_PITCH_DEG)
_COS_TILT = math.cos(_TILT_RAD)
_SIN_TILT = math.sin(_TILT_RAD)

print(f"[CAM_GEOMETRY] Pitch tilt={CAM_TILT_PITCH_DEG}° forward | Lever-arm offsets: Fwd={CAM_OFFSET_FORWARD_CM}cm, Right={CAM_OFFSET_RIGHT_CM}cm, Down={CAM_OFFSET_DOWN_CM}cm", flush=True)

def camera_to_uav(x_cam, y_cam, z_cam):
    """
    Transforms marker 3D position from camera coordinates to Drone Body Frame (FRD - Forward, Right, Down).
    Dynamic tilt and offsets are pulled live from config_manager.
    """
    # Undo the picture flips the tracker applies, so x_cam / y_cam are the sensor's own axes
    # (x = picture right = drone right, y = picture down = drone back, camera mounted normally).
    # A top-to-bottom flip negates y, a left-to-right flip negates x. The flips are fixed when
    # the camera starts, so read them from the tracker, not from the live settings.
    # CAM_FLIP_X / CAM_FLIP_Y are extra manual inversions on top (normally off).
    tracker = aruco_tracker if 'aruco_tracker' in globals() else None
    image_vflip = bool(getattr(tracker, '_vflip', getattr(args, 'vflip', False)))
    image_hflip = bool(getattr(tracker, '_hflip', getattr(args, 'hflip', False)))
    if image_hflip != bool(config_manager.get("CAM_FLIP_X", False)):
        x_cam = -x_cam
    if image_vflip != bool(config_manager.get("CAM_FLIP_Y", False)):
        y_cam = -y_cam

    # 1. Dynamic Pitch rotation around lateral axis (tilted forward from nadir)
    tilt_deg = float(config_manager.get("CAM_TILT_PITCH_DEG", 0.0))
    tilt_rad = math.radians(tilt_deg)
    cos_t = math.cos(tilt_rad)
    sin_t = math.sin(tilt_rad)

    x_forward = -y_cam * cos_t + z_cam * sin_t
    y_right   = x_cam
    z_down    = y_cam * sin_t + z_cam * cos_t

    # 2. Add physical lever-arm offset
    fwd_cm = float(config_manager.get("CAM_OFFSET_FWD_CM", 0.0))
    right_cm = float(config_manager.get("CAM_OFFSET_RIGHT_CM", 0.0))
    down_cm = float(config_manager.get("CAM_OFFSET_DOWN_CM", 0.0))

    x_uav = x_forward + fwd_cm
    y_uav = y_right   + right_cm
    z_uav = max(1.0, z_down + down_cm)

    return x_uav, y_uav, z_uav

def body_to_level(fwd_cm, right_cm, down_cm, attitude):
    """Body FRD vector -> level frame (roll and pitch removed, heading kept). None without attitude."""
    roll = getattr(attitude, "roll", None)
    pitch = getattr(attitude, "pitch", None)
    if roll is None or pitch is None:
        return None
    cr, sr, cp, sp = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch)
    # R = Ry(pitch) * Rx(roll), the yaw-free part of ArduPilot's body-to-NED rotation.
    y1 = cr * right_cm - sr * down_cm
    z1 = sr * right_cm + cr * down_cm
    return (cp * fwd_cm + sp * z1, y1, -sp * fwd_cm + cp * z1)


def draw_steer_dial(frame, fwd_cm, right_cm, full_scale_cm=50.0, on_target_cm=5.0, frame_label=""):
    """Dial on the right of the video: the drone seen from above, nose up, and an arrow to the
    target = the way precision landing moves the drone (body frame, independent of the picture)."""
    h, w = frame.shape[:2]
    r = int(min(w, h) * 0.11)
    cx, cy = w - r - 25, h // 2
    for radius, ring in ((r, (255, 255, 255)), (max(3, int(r * on_target_cm / full_scale_cm)), (0, 255, 0))):
        cv2.circle(frame, (cx, cy), radius, (0, 0, 0), 4)
        cv2.circle(frame, (cx, cy), radius, ring, 2, cv2.LINE_AA)
    # Drone: small triangle, nose up.
    s = max(6, r // 6)
    tri = np.array([[cx, cy - s], [cx - int(s * 0.7), cy + int(s * 0.7)], [cx + int(s * 0.7), cy + int(s * 0.7)]], np.int32)
    cv2.fillPoly(frame, [tri], (255, 255, 255), cv2.LINE_AA)
    cv2.putText(frame, "NOSE", (cx - 22, cy - r - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 4)
    cv2.putText(frame, "NOSE", (cx - 22, cy - r - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1, cv2.LINE_AA)
    if frame_label:
        (lw, _), _ = cv2.getTextSize(frame_label, cv2.FONT_HERSHEY_SIMPLEX, 0.4, 1)
        cv2.putText(frame, frame_label, (cx - lw // 2, cy + r - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 0, 0), 3)
        cv2.putText(frame, frame_label, (cx - lw // 2, cy + r - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (200, 200, 200), 1, cv2.LINE_AA)
    dist = math.hypot(fwd_cm, right_cm)
    if dist <= on_target_cm:
        color, label = (0, 255, 0), "ON TARGET"
    else:
        color = (0, 255, 255)
        k = min(1.0, dist / full_scale_cm) * r / dist
        tip = (int(cx + right_cm * k), int(cy - fwd_cm * k))
        cv2.arrowedLine(frame, (cx, cy), tip, (0, 0, 0), 6, cv2.LINE_AA, tipLength=0.3)
        cv2.arrowedLine(frame, (cx, cy), tip, color, 3, cv2.LINE_AA, tipLength=0.3)
        label = f"{dist:.0f} cm"
    (tw, _), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.55, 2)
    cv2.putText(frame, label, (cx - tw // 2, cy + r + 26), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 4, cv2.LINE_AA)
    cv2.putText(frame, label, (cx - tw // 2, cy + r + 26), cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 2, cv2.LINE_AA)


def marker_position_to_angle(x_uav, y_uav, z_uav):
    """
    Converts 3D body position (cm) to MAVLink LANDING_TARGET angles (radians).
    angle_x: lateral roll angle (positive right)
    angle_y: longitudinal pitch angle (negative forward, matching ArduPilot MAVLink convention)
    """
    angle_x = math.atan2(y_uav, z_uav)
    angle_y = math.atan2(-x_uav, z_uav)
    return (angle_x, angle_y)
        
#--------------------------------------------------
#-------------- CONNECTION  
#--------------------------------------------------    
#-- Connect to the vehicle with retry loop
if args.connect.startswith('udp') or args.connect.startswith('tcp') or args.connect.startswith('192.168.'):
    print(f'Connecting using {args.connect} (Network IP connection)...', flush=True)
else:
    print(f'Connecting using {args.connect} at {args.baud} baud...', flush=True)

while True:
    try:
        vehicle = MavlinkVehicle(args.connect, baud=args.baud)
        break
    except Exception as e:
        print(f"Connection failed: {e}. Retrying in 2s...", flush=True)
print("Vehicle connected successfully!!!", flush=True)

# Initialize Servo 16 to LOW (1000) at startup
print("[HANDSHAKE] Initializing Servo 16 to LOW (1000) at startup...", flush=True)
try:
    vehicle.set_servo(16, 1000)
except Exception as e:
    print(f"[HANDSHAKE] Error setting Servo 16 to 1000 at startup: {e}", flush=True)


@vehicle.on_message('SYS_STATUS')
def sys_status_battery_listener(self, name, message):
    """Cache MAVLink SYS_STATUS battery data as a fallback for DroneKit vehicle.battery."""
    global latest_battery_voltage, latest_battery_current, latest_battery_remaining
    voltage_mv = int(getattr(message, "voltage_battery", -1))
    current_ca = int(getattr(message, "current_battery", -1))
    remaining = int(getattr(message, "battery_remaining", -1))
    if voltage_mv > 0:
        latest_battery_voltage = voltage_mv / 1000.0
    if current_ca >= 0:
        latest_battery_current = current_ca / 100.0
    if remaining >= 0:
        latest_battery_remaining = remaining

#--------------------------------------------------
#-------------- FLIGHT CONTROLLER LOG/PARAM SERVICE
#--------------------------------------------------
# HTTP log browser, DataFlash download, and CUAV parameter viewer/write endpoints (fc_log_service.py).
# Optional env: JECH_FC_LOG_CACHE_DIR, JECH_FC_LOG_PORT, JECH_FC_LOG_DOWNLOAD_TIMEOUT_SEC, etc.
# No extra wiring here beyond start_log_services + disarm hook below.
# Single DroneKit Vehicle instance: pass-through only — fc_log_service does NOT call connect().
fc_log_service = start_log_services(vehicle)

#--------------------------------------------------
#-------------- LED CONTROLLER & FAILSAFE LISTENER
#--------------------------------------------------
led_controller = DroneLEDController()
led_controller.start()
alarm_controller = DroneAlarmController()
alarm_controller.start()

# Pi temperature / throttling: buzzer warning above 80 C, shown on the HUD and in the app,
# and new missions are refused while the Pi is throttling (see pi_thermal.py).
try:
    pi_thermal = PiThermalMonitor(on_overheat=lambda t: buzz('OVERHEAT'))
    pi_thermal.start()
except Exception as thermal_err:
    pi_thermal = None
    print(f"[THERMAL] Monitor disabled: {thermal_err}", flush=True)

#--------------------------------------------------
#-------------- SERVO CONTROLLER
#--------------------------------------------------
if args.no_servo:
    servo_controller = None
    print("[SERVO] Servo controller is DISABLED by --no-servo option.")
else:
    try:
        servo_controller = ServoController(
            vehicle=vehicle,
            port_name=args.servo_port,
            baudrate=1000000,
            is_mission_active_cb=lambda: mission_active_event.is_set()
        )
        
        # Load servo config from JSON
        import json
        servo_config_path = os.path.join(os.path.dirname(__file__), "..", "servo-config.json")
        st_config = {"min": 0, "max": 4095, "home": 0}
        sc09_configs = {3: {"min": 0, "max": 1023}, 4: {"min": 0, "max": 1023}}
        
        try:
            if os.path.exists(servo_config_path):
                with open(servo_config_path, "r") as f:
                    cfg = json.load(f)
                    st_config = cfg.get("st3215", st_config)
                    sc09_configs = {
                        3: cfg.get("sc09_3", sc09_configs.get(3, {"min": 0, "max": 1023})),
                        4: cfg.get("sc09_4", sc09_configs.get(4, {"min": 0, "max": 1023}))
                    }
        except Exception as ce:
            print(f"[SERVO] Failed to load config, using defaults: {ce}")

        # ST3215 uses 0-4095; SC09/SCSCL uses 0-1023.
        servo_controller.initialize_servos(st_config=st_config, sc09_configs=sc09_configs)
        servo_controller.start_monitoring()
        
        # Link to web service
        if fc_log_service:
            fc_log_service.servo_controller = servo_controller
            print("[SERVO] Web API endpoints activated.")

    except Exception as e:
        print(f"[SERVO] Failed to initialize servo controller: {e}")

# Video recordings go under ~/Videos/Precision-Land/<DDMMYYYY>/
if args.no_record:
    video_recorder = None
    print("[VIDEO] Automatic video recording is DISABLED by --no-record option.")
else:
    # Copy the live stream (no second encoder). Swapped for ArmedVideoRecorder below if the
    # RTSP streamer cannot start.
    video_recorder = StreamCopyRecorder(
        recordings_root_dir=flight_recordings_dir(),
        drone_id=DRONE_ID,
        rtsp_url=str(config_manager.get("RTSP_URL", "rtsp://127.0.0.1:8554/cam")),
    )

battery_failsafe_active = False
other_failsafe_active = False
crash_detected = False
confidence_score = 0.0
camera_active = False

# LED state updates must not depend on camera/Aruco execution.
# The main tracking loop can be removed/disabled during bring-up, but we still want
# LEDs to reflect basic vehicle state (armed, flight mode, altitude, failsafes).
def led_state_updater():
    """Continuously compute and push LED state from vehicle telemetry."""
    global confidence_score, camera_active
    last_state = None
    while True:
        try:
            # Safely read relative altitude and update alarm controller every iteration
            alt = getattr(getattr(vehicle.location, "global_relative_frame", None), "alt", None)
            try:
                alt = float(alt) if alt is not None else 0.0
            except Exception:
                alt = 0.0
            alarm_controller.set_altitude(alt)
            alarm_controller.set_armed(bool(getattr(vehicle, "armed", False)))
            _rf = getattr(vehicle, "rangefinder", None)
            _rf_d = getattr(_rf, "distance", None)
            alarm_controller.set_ground_distance(
                _rf_d if _rf_d is not None and time.time() - getattr(_rf, "time", 0.0) < 1.0 else None)
            alarm_controller.set_mode(getattr(getattr(vehicle, "mode", None), "name", ""))

            #--------------------------------------------------
            #-------------- LED CONTROL UPDATE (independent loop)
            #--------------------------------------------------
            # Determine the target LED state based on priorities
            target_led_state = DroneLEDController.STATE_DISARMED  # Default

            # Precision landing indicator is only meaningful when the camera pipeline is active.
            # If the camera is removed/disabled, this will stay False and will not override ARMED.
            # `confidence_threshold` is defined later in the file as part of the vision pipeline.
            # Use a safe fallback here so this thread works even when the camera code is removed
            # or initialization order changes.
            _confidence_threshold = globals().get("confidence_threshold", 20.0)
            is_precision_landing = (
                camera_active
                and (confidence_score >= _confidence_threshold)
                and (vehicle.mode.name in ['LAND', 'GUIDED', 'AUTO'])
            )

            # Check for Failsafes first (Highest Priority)
            if crash_detected:
                target_led_state = DroneLEDController.STATE_CRASH
            elif battery_failsafe_active:
                target_led_state = DroneLEDController.STATE_BAT_FAILSAFE
            elif other_failsafe_active:
                target_led_state = DroneLEDController.STATE_FAILSAFE

            # Check for Precision Landing
            elif is_precision_landing:
                target_led_state = DroneLEDController.STATE_PRECISION_LAND

            # Check Flight Modes
            elif vehicle.mode.name == 'LAND':
                target_led_state = DroneLEDController.STATE_LAND
            elif vehicle.mode.name == 'RTL':
                target_led_state = DroneLEDController.STATE_RTL

            # Check Armed Status
            elif not vehicle.armed:
                target_led_state = DroneLEDController.STATE_DISARMED
            else:
                # Armed and Flying or on Ground
                if alt < 0.4:  # below 40cm
                    target_led_state = DroneLEDController.STATE_ARMED_GROUND
                else:
                    target_led_state = DroneLEDController.STATE_FLYING

            # Update LED Controller only on changes to reduce SPI/PIO churn.
            if target_led_state != last_state:
                last_state = target_led_state
                led_controller.set_state(target_led_state)
                alarm_controller.set_state(target_led_state)
        except Exception as e:
            # Keep LEDs alive even if a telemetry attribute read glitches.
            print(f"[LED] State updater error: {e}")

        time.sleep(0.1)

# Start the independent LED updater thread.
threading.Thread(target=led_state_updater, daemon=True).start()

@vehicle.on_message('STATUSTEXT')
def listener(self, name, message):
    global battery_failsafe_active, other_failsafe_active, crash_detected
    text = message.text.upper()
    if "CRASH" in text:
        if "CLEARED" in text or "RECOVER" in text or "RESOLVED" in text:
            crash_detected = False
            print(f"[ALARM] CRASH Cleared: {text}")
        else:
            crash_detected = True
            print(f"[ALARM] CRASH Detected: {text}")
    elif "BATTERY" in text and "FAILSAFE" in text:
        if "CLEARED" in text or "RECOVER" in text or "RESOLVED" in text:
            battery_failsafe_active = False
            print(f"[LED] Battery Failsafe Cleared: {text}")
        else:
            battery_failsafe_active = True
            print("[LED] Battery Failsafe Detected!")
    elif "FAILSAFE" in text:
        # ArduPilot sends "PrecLand: Failsafe Measures" when landing without a target in sight;
        # this is normal vertical descent behavior and should not trigger vehicle alarms.
        if "PRECLAND" in text:
            pass
        elif "CLEARED" in text or "RECOVER" in text or "RESOLVED" in text:
            other_failsafe_active = False
            print(f"[LED] Failsafe Cleared: {text}")
        else:
            other_failsafe_active = True
            print(f"[LED] Failsafe Detected: {text}")

@vehicle.on_attribute('armed')
def armed_listener(self, attr_name, value):
    global battery_failsafe_active, other_failsafe_active, crash_detected
    if value:
        battery_failsafe_active = False
        other_failsafe_active = False
        crash_detected = False
        print("[LED] Armed - Resetting Failsafe Flags")
        # Start video recording in the background (non-blocking).
        if video_recorder is not None:
            try:
                video_recorder.start()
            except Exception as e:
                print(f"[VIDEO] Could not start recording: {e}")
    else:
        # Disarmed: background thread in fc_log_service waits briefly, then pulls the latest .bin
        # over QGC-style LOG_REQUEST_DATA chunks (same stack as HTTP /api/logs/latest).
        print("[LOG SERVICE] Disarm detected - triggering auto log download...")
        fc_log_service.auto_download_latest_log()
        # Stop recording (background thread will close the file).
        if video_recorder is not None:
            try:
                video_recorder.stop()
            except Exception as e:
                print(f"[VIDEO] Could not stop recording: {e}")


#--------------------------------------------------
#-------------- PARAMETERS  
#--------------------------------------------------
# DroneKit parameter writes can block startup (wait_ready() default 30s) on slow UART links.
# To match the instant log-download behavior (scripts/log_download.py), send MAVLink PARAM_SET
# directly on the already-open vehicle link and continue without waiting for a full param table.
def set_param_nonblocking(param_name: str, value: float, param_type: int) -> None:
    master = vehicle._master
    pid = param_name.encode("ascii", errors="ignore")[:16].ljust(16, b"\x00")
    master.mav.param_set_send(master.target_system, master.target_component, pid, float(value), int(param_type))
    print(f"[PARAM] Sent PARAM_SET {param_name}={value} type={param_type} (non-blocking)")

# PLND params (integers in ArduPilot; send as INT8 to avoid float-only semantics).
set_param_nonblocking("PLND_ENABLED", 1, mavutil.mavlink.MAV_PARAM_TYPE_INT8)
set_param_nonblocking("PLND_TYPE", 1, mavutil.mavlink.MAV_PARAM_TYPE_INT8)  # Mavlink landing backend
# Enable ContinueAfterLand (MIS_OPTIONS=4) and standard landing disarm delay (DISARM_DELAY=10)
# Delivery waypoint drops package and takes off in 2-3s (well before 10s delay expires).
# Final landing at base stays on ground, letting ArduPilot's landing detector safely auto-disarm motors.
set_param_nonblocking("DISARM_DELAY", 10, mavutil.mavlink.MAV_PARAM_TYPE_INT8)
set_param_nonblocking("MIS_OPTIONS", 4, mavutil.mavlink.MAV_PARAM_TYPE_INT16)  # Bit 2 = ContinueAfterLand
set_param_nonblocking("AUTO_OPTIONS", 135, mavutil.mavlink.MAV_PARAM_TYPE_INT16)  # Allow arm/takeoff in AUTO

# vehicle.parameters['LAND_REPOSITION']   = 0 # !!!!!! ONLY FOR SITL IF NO RC IS CONNECTED


# vehicle.parameters['RNGFND_TYPE']       = 10
# vehicle.parameters['RNGFND_MIN_CM']     = 1
# vehicle.parameters['RNGFND_MAX_CM']     = 10000
# vehicle.parameters['RNGFND_GNDCLEAR']   = 5     

# --- Start Firebase Listener ---
init_firebase_listener()

#--------------------------------------------------
#-------------- LANDING MARKER (DYNAMIC CONFIG)
#--------------------------------------------------    
# Pull live values from config_manager (fallback to code defaults)
# Single-marker tracking (pad mode off, and the tracker's base target) uses the small marker.
id_to_find      = int(config_manager.get("PLND_SMALL_MARKER_ID", 11))
marker_size     = float(config_manager.get("PLND_SMALL_MARKER_SIZE", 15.0))
freq_send       = max(1.0, float(config_manager.get("PLND_SEND_FREQ", 10.0)))

# Listener to auto-update tracker when parameters change live via WebTools
def _on_codebase_param_update(changed_dict):
    global id_to_find, marker_size, freq_send, confidence_threshold
    if "PLND_SMALL_MARKER_ID" in changed_dict and aruco_tracker is not None:
        new_id = int(changed_dict["PLND_SMALL_MARKER_ID"])
        id_to_find = new_id
        aruco_tracker.id_to_find = new_id
        print(f"[LIVE CONFIG] ArUco target ID auto-updated to: {new_id}", flush=True)
    if "PLND_SMALL_MARKER_SIZE" in changed_dict and aruco_tracker is not None:
        new_sz = float(changed_dict["PLND_SMALL_MARKER_SIZE"])
        marker_size = new_sz
        aruco_tracker.marker_size = new_sz
        print(f"[LIVE CONFIG] ArUco marker size auto-updated to: {new_sz} cm", flush=True)
    if "PLND_SEND_FREQ" in changed_dict:
        freq_send = max(1.0, float(changed_dict["PLND_SEND_FREQ"]))
        print(f"[LIVE CONFIG] Send frequency auto-updated to: {freq_send} Hz", flush=True)
    if "PLND_CONF_THRESH" in changed_dict:
        confidence_threshold = float(changed_dict["PLND_CONF_THRESH"])
        print(f"[LIVE CONFIG] Confidence threshold auto-updated to: {confidence_threshold}%", flush=True)

config_manager.subscribe(_on_codebase_param_update)

def landing_pad_layout():
    """(layout, big_ids, handover_cm) for ArucoSingleTracker.set_pad from the PLND_* params.

    Pad frame: origin at the small marker's centre (the aim point), x to the right, y up as the
    pad is printed: big marker below the small one, guide markers left and right of it.
    """
    small_id = int(config_manager.get("PLND_SMALL_MARKER_ID", 11))
    big_id = int(config_manager.get("PLND_BIG_MARKER_ID", 3))
    layout = {
        small_id: (0.0, 0.0, float(config_manager.get("PLND_SMALL_MARKER_SIZE", 15.0))),
        big_id: (0.0, -float(config_manager.get("PLND_BIG_MARKER_OFFSET", 38.5)),
                 float(config_manager.get("PLND_BIG_MARKER_SIZE", 50.0))),
    }
    guides = [g.strip() for g in str(config_manager.get("PLND_GUIDE_MARKER_IDS", "")).split(",") if g.strip()]
    spacing = float(config_manager.get("PLND_GUIDE_MARKER_SPACING", 25.0))
    guide_size = float(config_manager.get("PLND_GUIDE_MARKER_SIZE", 20.0))
    for gid, side in zip(guides[:2], (-1.0, 1.0)):
        layout[int(gid)] = (side * spacing, 0.0, guide_size)
    handover_cm = float(config_manager.get("PLND_HANDOVER_ALT", 3.0)) * 100.0
    return layout, [big_id], handover_cm


#--- Get the camera calibration path
# Find full directory path of this script, used for loading config and other files
cwd                 = path.dirname(path.abspath(__file__))
calib_path          = cwd+"/../opencv/"

# Raspberry Pi AI Camera (Sony IMX500) optics, from the datasheet.
IMX500_FOCAL_MM = 4.74
IMX500_PIXEL_UM = 1.55
IMX500_FULL_W, IMX500_FULL_H = 4056, 3040


def load_camera_intrinsics(calib_dir, resolution, vflip=False, hflip=False):
    """Return (camera_matrix, distortion) for the IMX500 at exactly `resolution`.

    The calibration files describe the sensor's own, unflipped picture. When the tracker
    flips the picture, the principal point and the matching tangential term are mirrored
    here to match (top-to-bottom: cy -> h-1-cy, p1 -> -p1; left-to-right: cx -> w-1-cx, p2 -> -p2).

    Uses opencv/cameraMatrix_imx500_<W>x<H>.txt and cameraDistortion_imx500_<W>x<H>.txt when
    a real calibration at this resolution exists. Otherwise builds nominal intrinsics from
    the sensor geometry. Never reuses a calibration from another camera or resolution:
    rescaling across aspect ratios gives wrong focal lengths and so wrong marker distances.
    """
    w, h = int(resolution[0]), int(resolution[1])
    matrix_file = path.join(calib_dir, f"cameraMatrix_imx500_{w}x{h}.txt")
    dist_file = path.join(calib_dir, f"cameraDistortion_imx500_{w}x{h}.txt")
    if path.isfile(matrix_file) and path.isfile(dist_file):
        print(f"[CAMERA] Using IMX500 calibration for {w}x{h}: {matrix_file}", flush=True)
        camera_matrix = np.loadtxt(matrix_file, delimiter=',')
        camera_distortion = np.loadtxt(dist_file, delimiter=',').reshape(-1).copy()
        if vflip:
            camera_matrix[1, 2] = (h - 1) - camera_matrix[1, 2]
            if camera_distortion.size > 2:
                camera_distortion[2] = -camera_distortion[2]
        if hflip:
            camera_matrix[0, 2] = (w - 1) - camera_matrix[0, 2]
            if camera_distortion.size > 3:
                camera_distortion[3] = -camera_distortion[3]
        if vflip or hflip:
            print(f"[CAMERA] Calibration mirrored for the picture flip (vflip={vflip}, hflip={hflip}): "
                  f"cx {camera_matrix[0, 2]:.1f}, cy {camera_matrix[1, 2]:.1f}", flush=True)
        return camera_matrix, camera_distortion

    # libcamera crops the sensor to the output aspect ratio (keeping the widest field of
    # view) and scales it, so pixels stay square: one scale factor for both axes.
    scale = max(w / IMX500_FULL_W, h / IMX500_FULL_H)
    f_px = IMX500_FOCAL_MM / (IMX500_PIXEL_UM * 1e-3) * scale
    camera_matrix = np.array([[f_px, 0.0, (w - 1) / 2.0],
                              [0.0, f_px, (h - 1) / 2.0],
                              [0.0, 0.0, 1.0]])
    camera_distortion = np.zeros(5)
    print(f"[CAMERA] WARNING: no IMX500 calibration for {w}x{h} ({matrix_file}). "
          f"Using nominal intrinsics fx=fy={f_px:.1f}px, no distortion correction. "
          f"Calibrate at this resolution for accurate landing.", flush=True)
    return camera_matrix, camera_distortion
# Camera resolution: Raspberry Pi AI Camera (Sony IMX500) / Picamera2
# Default: 640x360 or 1280x720 for high frame rate and low CPU processing overhead
# Using parsed resolution from CLI arguments.
if args.no_camera:
    aruco_tracker = None
    camera_active = False
    print("[CAMERA] Disabled via --no-camera option.", flush=True)
else:
    try:
        camera_matrix, camera_distortion = load_camera_intrinsics(calib_path, camera_resolution, args.vflip, args.hflip)
        aruco_tracker = ArucoSingleTracker(
            id_to_find=id_to_find,
            marker_size=marker_size,
            show_video=not args.no_video,
            axis_scale=0.01,
            camera_matrix=camera_matrix,
            camera_distortion=camera_distortion,
            camera_size=camera_resolution,
            calib_size=camera_resolution,  # intrinsics are already at the capture size
            target_fps=args.fps,
            focus_mode=args.focus,
            lens_position=args.lens_pos,
            vflip=args.vflip,
            hflip=args.hflip,
            aruco_dict_name=str(config_manager.get("PLND_ARUCO_DICT", "DICT_ARUCO_ORIGINAL")),
        )
        if bool(config_manager.get("PLND_DUAL_STAGE", False)):
            aruco_tracker.set_pad(*landing_pad_layout())
        camera_active = True
    except Exception as e:
        # Camera is optional during bring-up; LEDs and telemetry should still run without it.
        aruco_tracker = None
        camera_active = False
        print(f"[CAMERA] Disabled/unavailable, skipping ArUco tracking: {e}", flush=True)

# Initialize zero-latency RTSP Streamer for FPV HUD feed over MediaMTX / 5G link
try:
    stream_w = camera_resolution[0] if 'camera_resolution' in locals() else 1280
    stream_h = camera_resolution[1] if 'camera_resolution' in locals() else 720
    # A smaller stream saves encoding CPU (no hardware encoder on the Pi 5); detection still
    # uses the full camera image. The streamer scales each frame to this size.
    _stream_res = str(config_manager.get("RTSP_RESOLUTION", "camera")).strip().lower()
    if _stream_res not in ("", "camera"):
        try:
            _sw, _sh = (int(v) for v in _stream_res.split("x"))
            if _sw > 0 and _sh > 0 and _sw <= stream_w and _sh <= stream_h:
                stream_w, stream_h = _sw, _sh
            else:
                print(f"[STREAMER] RTSP_RESOLUTION {_stream_res} ignored (must not exceed the camera size)", flush=True)
        except ValueError:
            print(f"[STREAMER] RTSP_RESOLUTION '{_stream_res}' is not WxH; using the camera size", flush=True)
    # The encoder must be told the real frame rate: frames arrive at the camera rate, so a
    # higher declared rate would play the stream back slowed down and let latency build up.
    stream_fps = min(int(config_manager.get("RTSP_FPS", args.fps)), int(args.fps))
    rtsp_streamer = RTSPStreamer(rtsp_url=str(config_manager.get("RTSP_URL", "rtsp://127.0.0.1:8554/cam")),
                                 width=stream_w, height=stream_h,
                                 fps=stream_fps, bitrate=str(config_manager.get("RTSP_BITRATE", "2500k")),
                                 intra_refresh=bool(config_manager.get("RTSP_INTRA_REFRESH", True)))
    rtsp_streamer.start()
except Exception as stream_err:
    rtsp_streamer = None
    print(f"[STREAMER] Could not start RTSP streamer: {stream_err}", flush=True)

# Without the live stream there is nothing to copy: record by encoding frames instead.
if rtsp_streamer is None and isinstance(video_recorder, StreamCopyRecorder):
    video_recorder = ArmedVideoRecorder(
        recordings_root_dir=video_recorder.recordings_root_dir,
        drone_id=DRONE_ID,
    )
    print("[VIDEO] Live stream unavailable; flight recordings will be encoded separately.", flush=True)

# Full-quality recording from the camera pictures; the stream copy takes over if the Pi gets too hot.
if isinstance(video_recorder, StreamCopyRecorder) and str(config_manager.get("RECORD_QUALITY", "high")) == "high":
    video_recorder = QualityRecorder(
        recordings_root_dir=video_recorder.recordings_root_dir,
        drone_id=DRONE_ID,
        fallback=video_recorder,
        is_throttling=lambda: pi_thermal is not None and pi_thermal.throttling_now(),
    )
    print("[VIDEO] Flight recordings: full camera size, separate from the live stream.", flush=True)

# Radio link statistics (WFB-ng) for the HUD; optional, video works without it.
try:
    link_stats = LinkStats()
except Exception as link_err:
    link_stats = None
    print(f"[LINK STATS] Disabled: {link_err}", flush=True)

# FPV-style flight data on the video (level line, speed, height, home arrow, battery, graphs).
try:
    flight_hud = FlightHud(vehicle)
except Exception as flight_hud_err:
    flight_hud = None
    print(f"[HUD] Flight data overlay disabled: {flight_hud_err}", flush=True)
                
time_0 = 0.0
_plnd_stats = {"t": time.time(), "frames": 0, "found": 0, "sent": 0}

#--- Check mavlink standard
mavlink20 = 'MAVLINK20' in os.environ

#--------------------------------------------------
#-------------- ROLLING STABILITY BUFFER
#--------------------------------------------------
# Initialize detection stability buffer with dynamic size and threshold
buffer_size_val = int(config_manager.get("PLND_BUFFER_SIZE", 7))
detection_buffer = deque(maxlen=max(1, buffer_size_val))
last_known_position = None  # Store last known valid position (x_cm, y_cm, z_cm)
confidence_threshold = float(config_manager.get("PLND_CONF_THRESH", 20.0))

print(f"Rolling Stability Buffer initialized (size: {buffer_size_val}, threshold: {confidence_threshold}%)", flush=True)

last_recorded_ts = 0.0
last_hud_ts = 0.0
last_marker_seen = 0.0

_loop_error_count = 0
_loop_error_last_log = 0.0

# Every service is up (FC link, camera, stream, Firebase listener): play the startup melody.
print("[STARTUP] All services started", flush=True)
buzz('STARTUP')

while True:
    try:
        # Detect marker in current frame
        if aruco_tracker is None:
            # Camera disabled/unavailable: keep loop alive for telemetry / other services.
            marker_found, x_cm, y_cm, z_cm = (False, 0.0, 0.0, 0.0)
            time.sleep(0.05)
        else:
            # Disarmed: detect at PLND_IDLE_DETECT_HZ to save heat; armed: every frame.
            idle_hz = float(config_manager.get("PLND_IDLE_DETECT_HZ", 5.0) or 0.0)
            aruco_tracker.detect_interval_s = (
                0.0 if getattr(vehicle, "armed", False) or idle_hz <= 0 else 1.0 / idle_hz)
            track_res = aruco_tracker.track(loop=False)
            if track_res is not None and len(track_res) == 4:
                marker_found, x_cm, y_cm, z_cm = track_res
            else:
                marker_found, x_cm, y_cm, z_cm = (False, 0.0, 0.0, 0.0)

        # If armed, record the latest camera frame without blocking the tracking loop.
        # The tracker exposes the last frame so we don't open the camera twice.
        frame = getattr(aruco_tracker, "last_frame", None)
        if frame is not None:
            def _fmt(value, spec, missing="--"):
                # Telemetry values are None until the flight controller reports them
                # (for example no battery connected); the HUD must never block the video.
                try:
                    return format(float(value), spec)
                except (TypeError, ValueError):
                    return missing
            try:
                mode_str = getattr(getattr(vehicle, "mode", None), "name", "UNKNOWN")
                armed_str = "ARMED" if getattr(vehicle, "armed", False) else "DISARMED"
                alt_obj = getattr(getattr(vehicle, "location", None), "global_relative_frame", None)
                alt_m = getattr(alt_obj, "alt", None) if alt_obj else None
                batt_obj = getattr(vehicle, "battery", None)
                batt_v = getattr(batt_obj, "voltage", None) if batt_obj else None
                pad = getattr(aruco_tracker, "pad_info", None) if getattr(aruco_tracker, "pad", None) else None
                if pad is not None:
                    tag_str = (f"PAD {pad['stage']} {','.join(str(i) for i in pad['used'])} "
                               f"Z{_fmt(z_cm, '.0f')}cm HDG{pad['heading_deg']:+.0f}") if marker_found and pad else "SEARCHING PAD"
                else:
                    target_id = getattr(aruco_tracker, "id_to_find", None) or config_manager.get("PLND_SMALL_MARKER_ID", "?")
                    tag_str = f"LOCKED #{target_id} (Z: {_fmt(z_cm, '.0f')}cm)" if marker_found else "SEARCHING"
                if marker_found:
                    # Where the target is from the drone = the way precision landing will move it.
                    try:
                        fx_cm, fy_cm, fz_cm = camera_to_uav(x_cm, y_cm, z_cm)
                        # Show it along the ground (roll and pitch removed, heading kept), as the
                        # flight controller sees it after applying its own attitude.
                        level = body_to_level(fx_cm, fy_cm, fz_cm, getattr(vehicle, "attitude", None))
                        frame_label = "GROUND"
                        if level is None:
                            level, frame_label = (fx_cm, fy_cm, fz_cm), "BODY"
                        gx_cm, gy_cm, _ = level
                        tag_str += (f" | GO {'FWD' if gx_cm >= 0 else 'BACK'} {abs(gx_cm):.0f} "
                                    f"{'RIGHT' if gy_cm >= 0 else 'LEFT'} {abs(gy_cm):.0f}")
                        draw_steer_dial(frame, gx_cm, gy_cm, frame_label=frame_label)
                    except Exception:
                        pass
                frame_ts_hud = getattr(aruco_tracker, "last_frame_ts", 0.0)
                show_strip = flight_hud is not None and bool(config_manager.get("HUD_FLIGHT_DATA", True))
                color = (0, 255, 0) if marker_found else (0, 165, 255)
                cpu_text = pi_thermal.hud_text() if pi_thermal is not None else ""
                link_text, link_color = link_stats.hud_line() if link_stats is not None else ("", color)
                if show_strip:
                    if frame_ts_hud != last_hud_ts:      # never twice on one picture
                        last_hud_ts = frame_ts_hud
                        if marker_found:
                            last_marker_seen = time.time()
                        # Keep the middle clear while the landing marker is in view.
                        flight_hud.draw(frame, marker=(tag_str, color),
                                        link=(" | ".join(t for t in (link_text, cpu_text) if t), link_color),
                                        middle=time.time() - last_marker_seen > 1.0)
                else:
                    hud_text = (f"{mode_str} | {armed_str} | ALT:{_fmt(alt_m, '.1f')}m | "
                                f"BATT:{_fmt(batt_v, '.1f')}V | {tag_str}")
                    if cpu_text:
                        hud_text += f" | {cpu_text}"
                    cv2.putText(frame, hud_text, (25, 45), cv2.FONT_HERSHEY_SIMPLEX, 0.7, color, 2, cv2.LINE_AA)
                    if link_text:
                        # Dark outline first so the line stays readable on bright backgrounds.
                        cv2.putText(frame, link_text, (25, 78), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 4, cv2.LINE_AA)
                        cv2.putText(frame, link_text, (25, 78), cv2.FONT_HERSHEY_SIMPLEX, 0.6, link_color, 2, cv2.LINE_AA)
            except Exception as hud_err:
                if time.time() - _loop_error_last_log > 5.0:
                    print(f"[HUD] Overlay error (frame still streamed): {hud_err!r}", flush=True)
            if rtsp_streamer is not None:
                try:
                    rtsp_streamer.send_frame(frame)
                except Exception:
                    pass

        if getattr(vehicle, "armed", False) and video_recorder is not None:
            try:
                frame_ts = getattr(aruco_tracker, "last_frame_ts", 0.0)
                if frame is not None and frame_ts > last_recorded_ts:
                    # Limit submissions to target FPS to avoid queue buildup and save CPU/memory
                    if video_recorder.target_fps > 0 and frame_ts - last_recorded_ts >= (1.0 / video_recorder.target_fps):
                        video_recorder.submit(frame)
                        last_recorded_ts = frame_ts
            except Exception:
                pass
    
        # Update detection buffer (only from a new detection; a reused one is not new evidence,
        # and must not be sent to the flight controller as a fresh fix).
        fresh = bool(getattr(aruco_tracker, "last_result_fresh", True))
        if not fresh:
            pass
        elif marker_found:
            # Marker detected - append 1 and update last known position
            detection_buffer.append(1)
            x_uav_cm, y_uav_cm, z_uav_cm = camera_to_uav(x_cm, y_cm, z_cm)
            last_known_position = (x_uav_cm, y_uav_cm, z_uav_cm)
        else:
            # Marker not detected - append 0, keep last known position
            detection_buffer.append(0)
    
        # Calculate confidence score (percentage of successful detections in buffer)
        if len(detection_buffer) > 0:
            confidence_score = (sum(detection_buffer) / len(detection_buffer)) * 100.0
        else:
            confidence_score = 0.0
    
        # Send only a detection from THIS frame. ArduPilot timestamps LANDING_TARGET on arrival,
        # so re-sending an old body-frame position after the vehicle has moved or rotated would
        # look like a fresh, wrong fix. Between detections ArduPilot's estimator coasts on its own.
        if fresh:
            _plnd_stats["frames"] += 1
            if marker_found:
                _plnd_stats["found"] += 1
        if fresh and marker_found and confidence_score >= confidence_threshold:
            x_uav_cm, y_uav_cm, z_uav_cm = last_known_position
            dist_m = math.sqrt(x_uav_cm**2 + y_uav_cm**2 + z_uav_cm**2) * 0.01

            # Send every new detection, up to PLND_SEND_FREQ. The 0.75 margin lets a detection
            # through when frames arrive exactly at the limit (15 fps against 15 Hz); without it
            # timing jitter dropped every second frame and ArduPilot got about half the fixes.
            if time.time() - time_0 >= 0.75 / freq_send:
                time_0 = time.time()
                _plnd_stats["sent"] += 1
                status = "DETECTED" if marker_found else "TRACKING"
                print(f"[{status}] Conf: {confidence_score:.0f}% | Body FRD 3D: x={x_uav_cm:4.0f}cm y={y_uav_cm:4.0f}cm z={z_uav_cm:4.0f}cm | dist={dist_m:.2f}m", flush=True)
                send_land_message_v2(
                    x_m=x_uav_cm * 0.01,
                    y_m=y_uav_cm * 0.01,
                    z_m=z_uav_cm * 0.01,
                    dist_m=dist_m,
                    x_rad=0.0,
                    y_rad=0.0,
                    time_usec=time.time() * 1e6
                )
        else:
            # Low confidence or no position data - do not send
            # No print statements to avoid log spam
            pass

        # Every 5 s while the marker is in view: how many frames were processed, how many had
        # the marker, and how many LANDING_TARGET messages went to the flight controller.
        _now_stats = time.time()
        if _now_stats - _plnd_stats["t"] >= 5.0:
            _span = _now_stats - _plnd_stats["t"]
            if _plnd_stats["found"]:
                print(f"[PLND RATE] frames {_plnd_stats['frames'] / _span:.1f}/s | marker found "
                      f"{_plnd_stats['found'] / _span:.1f}/s | sent to FC {_plnd_stats['sent'] / _span:.1f}/s "
                      f"(limit {freq_send:.0f} Hz)", flush=True)
            _plnd_stats.update(t=_now_stats, frames=0, found=0, sent=0)

        # LED state is now driven by `led_state_updater()` (telemetry-only thread).
    except Exception as loop_error:
        # One bad frame or a transient MAVLink error must not end the program mid-landing:
        # every other thread is a daemon and would die with it.
        _loop_error_count += 1
        if time.time() - _loop_error_last_log > 5.0:
            _loop_error_last_log = time.time()
            print(f"[MAIN LOOP] [ERROR] {loop_error!r} (errors so far: {_loop_error_count})", flush=True)
            traceback.print_exc()
        time.sleep(0.05)
      
