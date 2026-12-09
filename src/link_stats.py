"""Radio link statistics for the video HUD.

scripts/wfb/wfb_stats.py sends one JSON datagram per second to UDP LINK_STATS_PORT:
  - role "down": video downlink, measured at the ground station and sent back through the tunnel
  - role "up":   command/tunnel uplink, measured on the drone itself
This module keeps the latest of each and formats them for cv2.putText.
"""
import json
import socket
import threading
import time

LINK_STATS_PORT = 5810
STALE_AFTER_S = 3.0


class LinkStats:
    def __init__(self, port=LINK_STATS_PORT):
        self._lock = threading.Lock()
        self._latest = {}  # role -> (receive time, stats dict)
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._sock.bind(("0.0.0.0", port))
        self._sock.settimeout(1.0)
        self._thread = threading.Thread(target=self._run, name="link-stats", daemon=True)
        self._thread.start()

    def _run(self):
        while True:
            try:
                data, _ = self._sock.recvfrom(4096)
                stats = json.loads(data.decode())
                role = stats.get("role")
                if role in ("down", "up"):
                    with self._lock:
                        self._latest[role] = (time.time(), stats)
            except socket.timeout:
                continue
            except (ValueError, UnicodeDecodeError, OSError):
                continue

    def get(self, role):
        """Latest stats for a role, or None if nothing arrived in the last STALE_AFTER_S."""
        with self._lock:
            entry = self._latest.get(role)
        if entry is None or time.time() - entry[0] > STALE_AFTER_S:
            return None
        return entry[1]

    def hud_line(self):
        """(text, BGR colour) for the HUD's link line."""
        down = self.get("down")
        up = self.get("up")
        if down is None:
            return "LINK: no ground stats", (0, 0, 255)

        def num(value, spec, unit=""):
            return "--" if value is None else f"{format(value, spec)}{unit}"

        text = (f"DL {num(down.get('rssi'), 'd', 'dBm')} SNR {num(down.get('snr'), 'd', 'dB')} "
                f"LOSS {num(down.get('loss_pct'), '.1f', '%')} FEC {down.get('fec', 0)} "
                f"{num(down.get('mbps'), '.1f', 'Mb/s')}")
        if up is not None:
            text += f" | UL {num(up.get('rssi'), 'd', 'dBm')} LOSS {num(up.get('loss_pct'), '.1f', '%')}"

        loss = down.get("loss_pct") or 0.0
        rssi = down.get("rssi")
        if loss >= 5.0 or (rssi is not None and rssi < -85) or not down.get("packets"):
            colour = (0, 0, 255)      # red
        elif loss >= 1.0 or (rssi is not None and rssi < -75):
            colour = (0, 215, 255)    # yellow
        else:
            colour = (0, 255, 0)      # green
        return text, colour
