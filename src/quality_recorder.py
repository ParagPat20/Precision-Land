"""
Full-quality flight recording, made on the drone itself.

Every camera picture (overlay included) is encoded at the full camera size straight to the SD
card, apart from the live stream, which is made smaller and heavily compressed for the radio.

The Pi 5 has no video encoder chip, so this costs about a third of one core. When the Pi gets so
hot that it slows itself down, or the card is nearly full, the rest of the flight is recorded by
the `fallback` recorder (a copy of the live stream, almost free) in a new part of the video.
"""
import os
import queue
import shutil
import subprocess
import threading
import time
from datetime import datetime

MAX_RATE = "8M"              # about 60 MB per minute at most
QUALITY_CRF = "20"           # lower = better picture, bigger file
HOT_FOR_S = 10.0             # a short peak is no reason to give up quality
MIN_FREE_BYTES = 3 * 1024 ** 3
MAX_PARTS = 3                # encoder failures before the fallback takes over
CHECK_EVERY_S = 2.0


class QualityRecorder:
    """start() on arming, submit() every picture, stop() on disarming. None of them blocks."""

    target_fps = 1000.0      # take every new camera picture

    def __init__(self, recordings_root_dir, drone_id, fallback, is_throttling=lambda: False,
                 clock=time.monotonic, free_bytes=None):
        self.recordings_root_dir = recordings_root_dir
        self.drone_id = drone_id
        self.fallback = fallback
        self._is_throttling = is_throttling
        self._clock = clock
        self._free_bytes = free_bytes or (lambda: shutil.disk_usage(recordings_root_dir).free)
        self._armed = False
        self._stop_evt = threading.Event()
        self._thread = None
        self._q = queue.Queue(maxsize=15)
        self.dropped = 0

    def is_active(self):
        return self._armed and self._thread is not None and self._thread.is_alive()

    def start(self):
        if self.is_active():
            return
        os.makedirs(self.recordings_root_dir, exist_ok=True)
        # Each flight has its own stop flag and queue, so a quick re-arm cannot mix two files.
        self._stop_evt, self._q = threading.Event(), queue.Queue(maxsize=15)
        self.dropped = 0
        self._armed = True
        self._thread = threading.Thread(target=self._run, args=(self._stop_evt, self._q),
                                        name="quality-recorder", daemon=True)
        self._thread.start()

    def stop(self):
        self._armed = False
        self._stop_evt.set()

    def submit(self, frame_bgr):
        if not self._armed or frame_bgr is None:
            return
        try:
            self._q.put_nowait(frame_bgr)
        except queue.Full:
            self.dropped += 1       # never hold up marker tracking

    # ---- background thread ----
    def _new_path(self, part):
        now = datetime.now()
        folder = os.path.join(self.recordings_root_dir, now.strftime("%d%m%Y"))
        os.makedirs(folder, exist_ok=True)
        suffix = "" if part == 1 else f"_part{part}"
        return os.path.join(folder, f"{self.drone_id}_{now.strftime('%H%M%S')}{suffix}.mp4")

    @staticmethod
    def _command(width, height, path_out):
        return [
            "ffmpeg", "-hide_banner", "-loglevel", "error", "-y",
            # Real arrival times: a skipped picture must not make the video run fast, or it
            # would no longer match the flight log.
            "-use_wallclock_as_timestamps", "1",
            "-f", "rawvideo", "-pix_fmt", "bgr24", "-video_size", f"{width}x{height}", "-framerate", "15",
            "-i", "-", "-an", "-fps_mode", "vfr",
            "-c:v", "libx264", "-preset", "ultrafast", "-crf", QUALITY_CRF,
            "-maxrate", MAX_RATE, "-bufsize", MAX_RATE, "-pix_fmt", "yuv420p",
            "-g", "30", "-threads", "2",
            # Fragmented: a power cut loses the last seconds, not the file.
            "-movflags", "+frag_keyframe+empty_moov+default_base_moof", "-flush_packets", "1",
            "-f", "mp4", path_out,
        ]

    def _start_encoder(self, frame, part):
        path_out = self._new_path(part)
        command = self._command(frame.shape[1], frame.shape[0], path_out)
        if os.name == "posix":
            command = ["nice", "-n", "10"] + command      # marker tracking goes first
        proc = subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.DEVNULL,
                                stderr=subprocess.DEVNULL)
        print(f"[VIDEO] Recording started (full quality {frame.shape[1]}x{frame.shape[0]}): {path_out}", flush=True)
        return proc

    @staticmethod
    def _finish(proc):
        if proc is None:
            return
        try:
            proc.stdin.close()          # end of input: ffmpeg completes the file
        except OSError:
            pass
        try:
            proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            proc.kill()

    def _run(self, stop_evt, q):
        proc, part, size = None, 0, None
        hot_since, next_check, why = None, 0.0, None
        try:
            while why is None and not (stop_evt.is_set() and q.empty()):
                now = self._clock()
                if now >= next_check:
                    next_check = now + CHECK_EVERY_S
                    hot_since = (hot_since if hot_since is not None else now) if self._is_throttling() else None
                    if hot_since is not None and now - hot_since >= HOT_FOR_S:
                        why = "the Pi is slowing down from heat"
                    elif self._free_bytes() < MIN_FREE_BYTES:
                        why = "the SD card is nearly full"
                    if why:
                        break
                try:
                    frame = q.get(timeout=0.2)
                except queue.Empty:
                    continue
                try:
                    if proc is None or frame.shape != size:
                        self._finish(proc)
                        part, size = part + 1, frame.shape
                        proc = self._start_encoder(frame, part)
                    proc.stdin.write(frame)         # the array's own memory, no copy
                except (OSError, ValueError) as e:
                    self._finish(proc)
                    proc = None
                    print(f"[VIDEO] Encoder failed: {e!r}", flush=True)
                    if part >= MAX_PARTS:
                        why = "the encoder keeps failing"
        except Exception as e:
            why = f"of an error ({e!r})"
        self._finish(proc)
        if why and not stop_evt.is_set():
            self._armed = False                     # stop taking pictures
            print(f"[VIDEO] Recording the live stream instead, because {why}", flush=True)
            self.fallback.start()
            stop_evt.wait()
            self.fallback.stop()
            thread = getattr(self.fallback, "_thread", None)
            if thread is not None:
                thread.join(timeout=8)
        print(f"[VIDEO] Recording stopped ({self.dropped} pictures skipped)", flush=True)
