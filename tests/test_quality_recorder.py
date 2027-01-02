"""Records real files with ffmpeg (needs ffmpeg and ffprobe in PATH, as on the Pi)."""
import glob, os, shutil, subprocess, sys, tempfile, time
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))
import numpy as np
import quality_recorder as qr


class Fallback:
    _thread = None
    def __init__(self): self.calls = []
    def start(self): self.calls.append("start")
    def stop(self): self.calls.append("stop")


def probe(path):
    out = subprocess.check_output(["ffprobe", "-v", "error", "-count_packets", "-show_entries",
                                   "stream=width,height,nb_read_packets:format=duration", "-of", "csv=p=0", path], text=True)
    return [float(v) for v in out.replace("\n", ",").strip(",").split(",")]


def wait_for(check, seconds=8):
    end = time.time() + seconds
    while not check() and time.time() < end: time.sleep(0.05)
    assert check()


def fly(rec, seconds, gap=None):
    """15 pictures a second; gap = (from, to) seconds without pictures."""
    start, n = time.time(), 0
    while time.time() - start < seconds:
        if not (gap and gap[0] < time.time() - start < gap[1]):
            rec.submit(np.full((720, 1280, 3), n * 3 % 255, np.uint8)); n += 1
        time.sleep(1 / 15)
    return n


root = tempfile.mkdtemp()
files = lambda: sorted(glob.glob(root + "/*/*.mp4"))
try:
    # Normal flight with a 1 s hole: full size, every picture kept, real time kept
    fb = Fallback()
    rec = qr.QualityRecorder(root, "T", fb, free_bytes=lambda: 10 ** 11)
    rec.submit(np.zeros((720, 1280, 3), np.uint8))            # disarmed: ignored
    rec.start(); rec.start(); assert rec.is_active()
    sent = fly(rec, 5, gap=(2, 3)); rec.stop(); rec._thread.join(8)
    assert len(files()) == 1 and not fb.calls
    w, h, frames, seconds = probe(files()[0])
    assert (w, h) == (1280, 720) and sent - frames <= 1 + rec.dropped and 4.3 < seconds < 5.5, (sent, frames, seconds)

    # Power cut: the file is still readable
    time.sleep(1); rec.start(); fly(rec, 5)
    copy = shutil.copy(files()[-1], root + "/cut.mp4")
    assert probe(copy)[2] >= 15
    rec.stop(); rec._thread.join(8)

    # Pi too hot for longer than HOT_FOR_S: the stream copy takes over until disarm
    qr.HOT_FOR_S, qr.CHECK_EVERY_S = 0.5, 0.1
    hot = [False]
    rec = qr.QualityRecorder(root, "HOT", fb, is_throttling=lambda: hot[0], free_bytes=lambda: 10 ** 11)
    rec.start(); fly(rec, 1); hot[0] = True; fly(rec, 1.5)
    wait_for(lambda: fb.calls == ["start"])
    assert rec._thread.is_alive(); rec.stop(); rec._thread.join(8); assert fb.calls == ["start", "stop"]
    assert probe([f for f in files() if "HOT" in f][0])[2] > 5
    hot[0] = False; rec.start(); fly(rec, 0.5); assert rec.is_active() and len(fb.calls) == 2   # next flight: full quality
    rec.stop(); rec._thread.join(8)

    # Card nearly full
    fb.calls.clear(); rec = qr.QualityRecorder(root, "FULL", fb, free_bytes=lambda: 10 ** 6)
    rec.start(); wait_for(lambda: fb.calls == ["start"]); rec.stop(); rec._thread.join(8)

    # Encoder that dies at once: a few tries, then the stream copy
    fb.calls.clear(); rec = qr.QualityRecorder(root, "BAD", fb, free_bytes=lambda: 10 ** 11)
    rec._command = lambda *a: [sys.executable, "-c", "pass"]
    rec.start(); fly(rec, 3); wait_for(lambda: fb.calls == ["start"]); rec.stop(); rec._thread.join(8)
finally:
    shutil.rmtree(root, ignore_errors=True)
print("quality recorder: all checks passed")
