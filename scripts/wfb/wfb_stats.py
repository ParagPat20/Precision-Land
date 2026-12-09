#!/usr/bin/env python3
"""Turn wfb_rx statistics into one JSON datagram per interval, for the video HUD.

wfb_rx (run with -l 1000) prints, per interval:
  <ts> RX_ANT <freq:mcs:bw> <antenna> <count:rssi_min:rssi_avg:rssi_max:snr_min:snr_avg:snr_max>
  <ts> PKT    <all:bytes_all:dec_err:session:data:uniq:fec_recovered:lost:bad:out:out_bytes>
Pipe its stdout into this script:

  wfb_rx ... -l 1000 wlan0 | wfb_stats.py --role down --dest 10.5.0.2:5810 --interval 1

Each datagram looks like
  {"role": "down", "rssi": -47, "snr": 34, "packets": 420, "lost": 0, "fec": 1,
   "bad": 0, "loss_pct": 0.0, "mbps": 2.45, "ts": 1765262400.1}
Other wfb_rx output (session and error lines) is passed through to stdout for the logs.
Standard library only.
"""
import argparse
import json
import socket
import sys
import time


def parse_dest(text):
    host, port = text.rsplit(":", 1)
    return host, int(port)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--role", required=True, help="down (video, measured on the ground) or up (measured on the drone)")
    ap.add_argument("--dest", required=True, type=parse_dest, help="host:port for the JSON datagrams")
    ap.add_argument("--interval", type=float, default=1.0, help="wfb_rx -l interval in seconds")
    args = ap.parse_args()

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    antennas = {}  # antenna id -> (rssi_avg, snr_avg) for the current interval

    for line in sys.stdin:
        fields = line.rstrip("\n").split("\t")
        kind = fields[1] if len(fields) > 1 else ""
        try:
            if kind == "RX_ANT" and len(fields) >= 5:
                vals = [int(v) for v in fields[4].split(":")]
                if len(vals) >= 7:
                    antennas[fields[3]] = (vals[2], vals[5])
                continue
            if kind == "PKT":
                vals = [int(v) for v in fields[2].split(":")]
                if len(vals) < 11:
                    continue  # wfb_tx-style PKT line, not receiver stats
                _all, _b_all, _dec_err, _session, data, _uniq, fec, lost, bad, out, out_bytes = vals[:11]
                rssi = max((a[0] for a in antennas.values()), default=None)
                snr = max((a[1] for a in antennas.values()), default=None)
                antennas = {}
                stats = {
                    "role": args.role,
                    "rssi": rssi,
                    "snr": snr,
                    "packets": data,
                    "lost": lost,
                    "fec": fec,
                    "bad": bad,
                    "loss_pct": round(100.0 * lost / (out + lost), 2) if (out + lost) else (100.0 if data == 0 else 0.0),
                    "mbps": round(out_bytes * 8 / args.interval / 1e6, 2),
                    "ts": time.time(),
                }
                try:
                    sock.sendto(json.dumps(stats).encode(), args.dest)
                except OSError:
                    pass  # tunnel not up yet; next interval retries
                continue
        except ValueError:
            pass
        sys.stdout.write(line)
        sys.stdout.flush()


if __name__ == "__main__":
    main()
