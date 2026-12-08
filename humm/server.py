"""HUMM live page: is anyone home, are they moving, are they breathing.

    python3 humm/server.py                    # emulator (no hardware)  -> http://localhost:8003
    python3 humm/server.py --serial auto      # your ESP32 over USB
    python3 humm/server.py --serial /dev/cu.usbserial-0001
"""
import os
import sys
_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))   # repo root, so 'import humm' works
if _ROOT not in sys.path:
    sys.path.insert(0, _ROOT)

import argparse
import base64
import json
import threading
import time
from http.server import ThreadingHTTPServer, BaseHTTPRequestHandler

from humm.link import SerialLink, find_ports
from humm.emulator import EmuLink
from humm.runner import Humm

WEB = os.path.join(os.path.dirname(os.path.abspath(__file__)), "web")


def lan_ip():
    import socket
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect(("10.255.255.255", 1))
        return s.getsockname()[0]
    except OSError:
        return "127.0.0.1"
    finally:
        s.close()


class Runner:
    def __init__(self, link, calibrate_s):
        self.humm = Humm(link, auto_calibrate_s=calibrate_s)
        self.lock = threading.Lock()
        self.emulated = isinstance(link, EmuLink)
        threading.Thread(target=self.loop, daemon=True).start()

    def loop(self):
        while True:
            with self.lock:
                self.humm.step()
            time.sleep(0.01)

    def command(self, b):
        with self.lock:
            if b.get("cmd") == "calibrate":
                self.humm.det.calibrate(float(b.get("seconds", 30)))
            elif b.get("cmd") == "rate":
                self.humm.link.send(f"rate {int(b.get('hz', 100))}")

    def state(self):
        with self.lock:
            s = self.humm.state()
            s["emulated"] = self.emulated
            if self.emulated:
                s["truth"] = self.humm.link.house.activity(self.humm.t)
            return s

    def waterfall(self):
        with self.lock:
            w = self.humm.waterfall()
        return {"rows": int(w.shape[0]), "cols": int(w.shape[1]) if w.ndim == 2 else 52,
                "data": base64.b64encode(w.tobytes()).decode()}


def make_handler(runner):
    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def _send(self, code, body, ctype):
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path in ("/", "/index.html"):
                with open(os.path.join(WEB, "humm.html"), "rb") as f:
                    return self._send(200, f.read(), "text/html; charset=utf-8")
            if self.path == "/api/state":
                return self._send(200, json.dumps(runner.state()).encode(), "application/json")
            if self.path == "/api/waterfall":
                return self._send(200, json.dumps(runner.waterfall()).encode(), "application/json")
            self._send(404, b"not found", "text/plain")

        def do_POST(self):
            n = int(self.headers.get("Content-Length", 0))
            try:
                runner.command(json.loads(self.rfile.read(n) or b"{}"))
                self._send(200, b'{"ok":true}', "application/json")
            except Exception as e:                                  # bad input: tell the page, keep running
                self._send(400, json.dumps({"error": str(e)}).encode(), "application/json")
    return H


def main():
    ap = argparse.ArgumentParser(description="KAlintech HUMM live")
    ap.add_argument("--serial", default=None, help="'auto' or a port like /dev/cu.usbserial-0001 (default: emulator)")
    ap.add_argument("--port", type=int, default=8003)
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--speed", type=float, default=1.0, help="emulator speed-up")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--calibrate", type=float, default=30.0, help="seconds of empty-house calibration at start (0 = off)")
    args = ap.parse_args()
    if args.serial:
        port = args.serial
        if port == "auto":
            ports = find_ports()
            if not ports:
                sys.exit("No ESP32 found. Plug it in, or pass --serial /dev/cu.<name> (ls /dev/cu.*)")
            port = ports[0]
        link = SerialLink(port)
        print(f"HUMM on {port}. Leave the house/room empty for the first {args.calibrate:.0f} s (calibration).")
    else:
        link = EmuLink(seed=args.seed, speed=args.speed)
        print("HUMM emulator: empty -> someone walks in -> sits still (breathing 15/min) -> leaves, on a loop.")
    runner = Runner(link, args.calibrate or None)
    srv = ThreadingHTTPServer((args.host, args.port), make_handler(runner))
    print(f"KAlintech HUMM live:  http://localhost:{args.port}   (other devices: http://{lan_ip()}:{args.port})")
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
