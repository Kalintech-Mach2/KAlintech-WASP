#!/usr/bin/env python3
"""KAlintech SENTRY - live server.

    python3 sentry/server.py                       # open http://localhost:8000
    python3 sentry/server.py --scenario busy --port 8080
    python3 sentry/server.py --headless --scenario intruder --duration 60 --csv run.csv

Only needs Python 3.10+ and numpy. The dashboard is plain HTML/JS (no internet needed),
so the same thing runs on a Raspberry Pi in a field with the laptop on its hotspot.
"""
import os
import sys
_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))   # repo root, so 'import sentry' works
sys.path[:] = [p for p in sys.path if os.path.abspath(p or ".") != os.path.dirname(os.path.abspath(__file__))]
sys.path.insert(0, _ROOT)

import argparse
import json
import os
import socket
import sys
import threading
import time
from http.server import ThreadingHTTPServer, BaseHTTPRequestHandler

from sentry.engine import Engine
from sentry.sim import SCENARIOS

WEB = os.path.join(os.path.dirname(os.path.abspath(__file__)), "web")


class Runner:
    """Runs the engine in real time on a background thread and keeps the latest frame."""

    def __init__(self, engine):
        self.engine = engine
        self.lock = threading.Lock()
        self.cond = threading.Condition()
        self.frame = b"{}"
        self.frame_id = 0
        self.paused = False
        self.speed = 1.0
        self.show_truth = True
        self._stop = False

    def loop(self):
        period = self.engine.dt
        next_t = time.perf_counter()
        carry = 0.0
        while not self._stop:
            with self.lock:
                if not self.paused:
                    carry += self.speed
                    while carry >= 1.0:
                        self.engine.step()
                        carry -= 1.0
                snap = self.engine.snapshot(show_truth=self.show_truth)
                snap["paused"] = self.paused
                snap["speed"] = self.speed
                snap["show_truth"] = self.show_truth
            data = json.dumps(snap, separators=(",", ":")).encode()
            with self.cond:
                self.frame = data
                self.frame_id += 1
                self.cond.notify_all()
            next_t += period
            time.sleep(max(0.0, next_t - time.perf_counter()))
            if time.perf_counter() - next_t > 1.0:      # fell badly behind (laptop slept): resync
                next_t = time.perf_counter()

    def command(self, body):
        cmd = body.get("cmd")
        with self.lock:
            if cmd == "pause":
                self.paused = bool(body.get("value", not self.paused))
            elif cmd == "speed":
                self.speed = max(0.25, min(8.0, float(body["value"])))
            elif cmd == "truth":
                self.show_truth = bool(body["value"])
            elif cmd == "step":
                self.engine.step()
            else:
                args = {k: v for k, v in body.items() if k != "cmd"}
                self.engine.command(cmd, **args)


def make_handler(runner):
    class Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, *a):
            pass

        def _send(self, code, body, ctype):
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path in ("/", "/index.html"):
                with open(os.path.join(WEB, "index.html"), "rb") as f:
                    return self._send(200, f.read(), "text/html; charset=utf-8")
            if self.path == "/state":
                with runner.cond:
                    return self._send(200, runner.frame, "application/json")
            if self.path == "/stream":
                return self._stream()
            self._send(404, b"not found", "text/plain")

        def _stream(self):
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream")
            self.send_header("Cache-Control", "no-cache")
            self.send_header("Connection", "keep-alive")
            self.end_headers()
            seen = -1
            try:
                while True:
                    with runner.cond:
                        runner.cond.wait_for(lambda: runner.frame_id != seen, timeout=2.0)
                        seen, data = runner.frame_id, runner.frame
                    self.wfile.write(b"data: " + data + b"\n\n")
                    self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError, OSError):
                pass

        def do_POST(self):
            if self.path != "/api/cmd":
                return self._send(404, b"not found", "text/plain")
            n = int(self.headers.get("Content-Length", 0))
            try:
                runner.command(json.loads(self.rfile.read(n) or b"{}"))
                self._send(200, b'{"ok":true}', "application/json")
            except Exception as e:  # report bad commands back to the page
                self._send(400, json.dumps({"ok": False, "error": str(e)}).encode(), "application/json")

    return Handler


def lan_ip():
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("10.255.255.255", 1))
        ip = s.getsockname()[0]
        s.close()
        return ip
    except OSError:
        return "127.0.0.1"


def headless(args):
    e = Engine(args.scenario, seed=args.seed, csv_path=args.csv)
    n = int(args.duration / e.dt)
    for _ in range(n):
        e.step()
    e.close()
    s = e.stats()
    f = lambda v, fmt: "n/a" if v is None else format(v, fmt)
    print(f"scenario {args.scenario}  seed {args.seed}  {args.duration:.0f} s  ({s['scans']} scans)")
    print(f"  raw radar error (RMS)     {f(s['raw_rmse'], '.3f')} m")
    print(f"  tracked error (RMS)       {f(s['trk_rmse'], '.3f')} m   ({f(s['improvement'], '.0f')}% better)")
    print(f"  track coverage            {f(s['coverage'], '.1f')} %")
    print(f"  ID changes                {s['id_changes']}")
    print(f"  false tracks              {s['false_tracks']}")
    print(f"  mount on target           {f(s['on_target'], '.1f')} %")
    print(f"  processing per scan       {f(s['proc_ms'], '.2f')} ms")
    print("events:")
    for ev in e.events:
        if ev["level"] in ("alert", "warn"):
            print(f"  {ev['t']:6.1f}s  {ev['level'].upper():5s}  {ev['msg']}")
    if args.csv:
        print(f"track log written to {args.csv}")


def main():
    ap = argparse.ArgumentParser(description="KAlintech radar tracker (simulation)")
    ap.add_argument("--scenario", default="intruder", choices=list(SCENARIOS))
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--port", type=int, default=8000)
    ap.add_argument("--host", default="0.0.0.0", help="0.0.0.0 = reachable from other devices on your wifi")
    ap.add_argument("--csv", help="write a per-scan track log (opens in Excel/MATLAB)")
    ap.add_argument("--headless", action="store_true", help="no server: run, print results, exit")
    ap.add_argument("--duration", type=float, default=60.0)
    args = ap.parse_args()

    if args.headless:
        return headless(args)

    runner = Runner(Engine(args.scenario, seed=args.seed, csv_path=args.csv))
    threading.Thread(target=runner.loop, daemon=True).start()
    srv = ThreadingHTTPServer((args.host, args.port), make_handler(runner))
    srv.daemon_threads = True
    print(f"KAlintech SENTRY live:  http://localhost:{args.port}   (other devices: http://{lan_ip()}:{args.port})")
    print("Ctrl+C to stop")
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        print("\nstopped")
        runner._stop = True
        runner.engine.close()
        sys.exit(0)


if __name__ == "__main__":
    main()
