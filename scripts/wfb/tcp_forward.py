#!/usr/bin/env python3
"""Forward TCP connections from the ground station to the drone over the WFB-ng tunnel.

Started by wfb_gs.sh. With WSL mirrored networking, a port opened here is also reachable
from Windows at localhost, so the drone's WebTools opens at http://localhost:8765 even when
the drone is only reachable over the radio link. Standard library only.

usage: tcp_forward.py LISTEN_PORT DEST_HOST:DEST_PORT [LISTEN_PORT DEST_HOST:DEST_PORT ...]
"""
import socket
import sys
import threading


def pipe(src, dst):
    try:
        while True:
            data = src.recv(65536)
            if not data:
                break
            dst.sendall(data)
    except OSError:
        pass
    finally:
        for s in (src, dst):
            try:
                s.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            s.close()


def handle(client, dest):
    try:
        upstream = socket.create_connection(dest, timeout=10)
    except OSError as err:
        print(f"[TCP FORWARD] cannot reach {dest[0]}:{dest[1]}: {err}", flush=True)
        client.close()
        return
    upstream.settimeout(None)
    for a, b in ((client, upstream), (upstream, client)):
        threading.Thread(target=pipe, args=(a, b), daemon=True).start()


def serve(listen_port, dest):
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(("0.0.0.0", listen_port))
    srv.listen(32)
    print(f"[TCP FORWARD] localhost:{listen_port} -> {dest[0]}:{dest[1]}", flush=True)
    while True:
        client, _ = srv.accept()
        threading.Thread(target=handle, args=(client, dest), daemon=True).start()


def main():
    args = sys.argv[1:] or ["8765", "10.5.0.2:8765"]
    pairs = list(zip(args[0::2], args[1::2]))
    threads = []
    for port, dest in pairs:
        host, dport = dest.rsplit(":", 1)
        t = threading.Thread(target=serve, args=(int(port), (host, int(dport))), daemon=True)
        t.start()
        threads.append(t)
    for t in threads:
        t.join()


if __name__ == "__main__":
    main()
