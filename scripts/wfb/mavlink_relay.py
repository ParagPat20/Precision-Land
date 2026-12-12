#!/usr/bin/env python3
"""Bidirectional UDP relay between the drone's MAVProxy and a GCS on Windows.

The Pi's MAVProxy has a UDP server port (udpin:0.0.0.0:14550) that only starts sending
once a client has sent it something. This relay keeps that registration alive, forwards
everything from the drone to the GCS (QGroundControl listens on UDP 14550), and sends the
GCS's replies back to the drone. Standard library only.

Both sockets use fixed local ports, so when the ground station restarts (a card reset) the
GCS keeps seeing the same sender and Mission Planner/QGC keep the connection instead of
answering the old, dead port.

usage: mavlink_relay.py DRONE_HOST:PORT GCS_HOST:PORT
"""
import select
import socket
import sys
import time


def parse(addr):
    host, port = addr.rsplit(":", 1)
    return host, int(port)


DRONE_SIDE_PORT = 14570  # our port towards the drone's MAVProxy
GCS_SIDE_PORT = 14571    # our port towards the GCS: the address Mission Planner locks on to


def bound_socket(port):
    """UDP socket on a fixed local port; any free port if it is taken."""
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    try:
        sock.bind(("0.0.0.0", port))
    except OSError as err:
        print(f"[MAVLINK RELAY] port {port} busy ({err}); using a random port, "
              f"the GCS may need a reconnect after restarts", flush=True)
        sock.bind(("0.0.0.0", 0))
    return sock


def main():
    drone = parse(sys.argv[1] if len(sys.argv) > 1 else "10.5.0.2:14550")
    gcs = parse(sys.argv[2] if len(sys.argv) > 2 else "127.0.0.1:14550")

    to_drone = bound_socket(DRONE_SIDE_PORT)
    to_gcs = bound_socket(GCS_SIDE_PORT)
    print(f"[MAVLINK RELAY] drone {drone[0]}:{drone[1]} <-> GCS {gcs[0]}:{gcs[1]}", flush=True)

    last_from_drone = 0.0
    last_poke = 0.0
    drone_bytes = gcs_bytes = 0
    last_report = time.time()
    while True:
        now = time.time()
        # Register with MAVProxy's server port until (and while) the drone talks to us.
        if now - last_from_drone > 2.0 and now - last_poke > 1.0:
            try:
                to_drone.sendto(b"\x00", drone)
            except OSError:
                pass
            last_poke = now
        ready, _, _ = select.select([to_drone, to_gcs], [], [], 0.5)
        for sock in ready:
            try:
                data, src = sock.recvfrom(65535)
            except OSError:
                continue
            if sock is to_drone:
                last_from_drone = time.time()
                drone_bytes += len(data)
                to_gcs.sendto(data, gcs)
            else:
                gcs_bytes += len(data)
                to_drone.sendto(data, drone)
        if now - last_report > 30:
            print(f"[MAVLINK RELAY] drone->GCS {drone_bytes} B, GCS->drone {gcs_bytes} B in last 30 s", flush=True)
            drone_bytes = gcs_bytes = 0
            last_report = now


if __name__ == "__main__":
    main()
