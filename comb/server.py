#!/usr/bin/env python3
"""KAlintech COMB - live 3D room scan viewer (simulation).

    python3 comb/server.py                 # open http://localhost:8001 , press Start scan
    python3 comb/server.py --autostart --speed 10
    python3 comb/server.py --headless --ply room.ply      # scan, measure, save, exit
    python3 comb/server.py --ocellus auto       # a REAL OCELLUS 2 lidar on USB (or --ocellus emulate:studio)

Runs alongside SENTRY (port 8000). Same coordinate frame, so they can be merged (QUEEN).
"""
import os
import sys
_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))   # repo root, so 'import comb' works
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
from urllib.parse import urlparse, parse_qs

import numpy as np

from comb.scanner import Scanner, Live, LIVE_MODES, list_sensors, load_sensor
from comb.scenes import list_scenes, load_scene
from comb.analysis import measure_room, ply_bytes

ROOT = os.path.dirname(os.path.abspath(__file__))
WEB = os.path.join(ROOT, "web")
VENDOR = os.path.join(os.path.dirname(ROOT), "shared", "vendor")
TICK = 0.05


class Runner:
    """Holds the map scan, the live scan and the actors' chosen behaviours."""

    def __init__(self, seed=1, speed=1.0, scene="house", sensor="stl19p", people=False, ocellus_link=None, ocellus_calib=None):
        self.lock = threading.Lock()
        self.ocellus_link, self.ocellus_calib = ocellus_link, ocellus_calib          # real hardware instead of the simulator
        if ocellus_link is not None:
            scene, sensor, people = "real", "ocellus_real", False
        self.seed = seed
        self.speed = speed
        self.scan_id = 1
        self.opts = {"scene": scene, "sensor": sensor, "people": people, "software": True}
        self.actions = {"human": "routine", "dog": "routine"}
        self.scanner = self._new_scanner()
        self.measured = None
        self.live = None
        self.live_id = 0
        self._stop = False
        self._config = None

    def _new_scanner(self):
        if self.ocellus_link is not None:
            from ocellus.comb_adapter import K2Scanner
            return K2Scanner(self.ocellus_link, self.ocellus_calib)
        actors = dict(self.actions) if self.opts["people"] else None
        return Scanner(self.opts["scene"], self.opts["sensor"], seed=self.seed, actors=actors,
                       software=self.opts.get("software", True))

    def config(self):
        if self._config is None and self.ocellus_link is not None:
            self._config = {"scenes": [{"key": self.opts["scene"], "name": "Real room"}],
                            "sensors": [{"key": self.opts["sensor"], "name": "KAlintech OCELLUS 2 (real)", "price": "",
                                         "mode": "rotating_2d", "scan_s": self.scanner.total_time}],
                            "live_modes": {}, "actions": {"human": ["off"], "dog": ["off"]}}
        if self._config is None:
            sensors = []
            for k in list_sensors():
                sp = load_sensor(k)
                t = Scanner(self.scanner.scene, k).total_time
                sensors.append({"key": k, "name": sp["name"], "price": sp.get("price", ""),
                                "mode": sp["mode"], "scan_s": t})
            scenes = [{"key": k, "name": load_scene(k).name} for k in list_scenes()]
            self._config = {"scenes": scenes, "sensors": sensors, "live_modes": LIVE_MODES,
                            "actions": {"human": ["routine", "walk", "stand", "sit", "off"],
                                        "dog": ["routine", "walk", "sit", "lie", "off"]}}
        return self._config

    def loop(self):
        nxt = time.perf_counter()
        while not self._stop:
            with self.lock:
                if self.live is not None:
                    self.live.advance(TICK)                    # live always runs in real time
                else:
                    was = self.scanner.status
                    self.scanner.advance(TICK * self.speed)
                    if was != "done" and self.scanner.status == "done":
                        self.measured = measure_room(self.scanner.points[:self.scanner.n],
                                                     tuple(self.scanner.scene.device))
            nxt += TICK
            time.sleep(max(0.0, nxt - time.perf_counter()))
            if time.perf_counter() - nxt > 1.0:
                nxt = time.perf_counter()

    def command(self, body):
        cmd = body.get("cmd")
        with self.lock:
            s = self.scanner
            if cmd == "start":
                self.live = None
                s.start()
            elif cmd == "pause":
                s.pause() if s.status == "scanning" else s.start()
            elif cmd == "reset" and self.ocellus_link is not None:
                self.scan_id += 1
                self.scanner.pause() if self.scanner.status == "scanning" else None
                self.scanner = self._new_scanner()
                self.measured = None
                if body.get("start"):
                    self.scanner.start()
            elif cmd == "live" and self.ocellus_link is not None:
                raise ValueError("live view needs the simulator for now (real OCELLUS 2: use ocellus/tool.py raw)")
            elif cmd == "reset":
                for k in ("scene", "sensor", "people", "software"):
                    if k in body:
                        self.opts[k] = body[k]
                if self.opts["scene"] not in list_scenes() or self.opts["sensor"] not in list_sensors():
                    raise ValueError("unknown scene or sensor")
                self.seed += 1
                self.scan_id += 1
                self.live = None
                self.scanner = self._new_scanner()
                self.measured = None
                if body.get("start"):
                    self.scanner.start()
            elif cmd == "speed":
                self.speed = max(0.25, min(200.0, float(body["value"])))
            elif cmd == "actor":
                who, action = body["who"], body["action"]
                if action not in self.config()["actions"].get(who, []):
                    raise ValueError("unknown actor/action")
                self.actions[who] = action
                if self.live is not None and self.live.cast:
                    self.live.cast.set_action(who, action)
            elif cmd == "live":
                mode = body.get("mode", "off")
                if mode == "off":
                    self.live = None
                elif mode in LIVE_MODES:
                    if s.status == "scanning":
                        s.pause()
                    if self.live is None:
                        self.live_id += 1
                        self.live = Live(self.opts["scene"], self.opts["sensor"], seed=self.seed,
                                         actions=dict(self.actions), mode=mode)
                    else:
                        self.live.set_mode(mode)
                else:
                    raise ValueError("unknown live mode")
            else:
                raise ValueError(f"unknown command {cmd}")

    def state(self):
        with self.lock:
            st = self.scanner.stats()
            st.update(scan_id=self.scan_id, speed=self.speed, measured=self.measured,
                      true_room=self.scanner.scene.truth, device=self.scanner.scene.device.tolist(),
                      capacity=int(len(self.scanner.points)), opts=self.opts, actions=self.actions,
                      live=(dict(self.live.stats(), id=self.live_id) if self.live else None))
        return st

    def points(self, start, limit=250_000):
        with self.lock:
            n = self.scanner.n
            start = max(0, min(start, n))
            end = min(n, start + limit)
            return self.scanner.points[start:end].copy(), self.scan_id

    def live_points(self, persist):
        with self.lock:
            if self.live is None:
                return np.zeros((0, 5), np.float32)
            return self.live.recent(persist)

    def actor_mesh(self):
        with self.lock:
            cast = self.live.cast if self.live is not None else self.scanner.cast
            return cast.mesh_json() if cast else []


def make_handler(runner):
    class H(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, *a):
            pass

        def _send(self, code, body, ctype, extra=None):
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            for k, v in (extra or {}).items():
                self.send_header(k, v)
            self.end_headers()
            self.wfile.write(body)

        def _file(self, path, ctype):
            with open(path, "rb") as f:
                self._send(200, f.read(), ctype)

        def do_GET(self):
            u = urlparse(self.path)
            if u.path in ("/", "/index.html"):
                return self._file(os.path.join(WEB, "comb.html"), "text/html; charset=utf-8")
            if u.path == "/vendor/three.module.min.js":
                return self._file(os.path.join(VENDOR, "three.module.min.js"), "text/javascript")
            if u.path == "/state":
                return self._send(200, json.dumps(runner.state()).encode(), "application/json")
            if u.path == "/points":
                start = int(parse_qs(u.query).get("from", ["0"])[0])
                pts, sid = runner.points(start)
                return self._send(200, np.ascontiguousarray(pts, "<f4").tobytes(), "application/octet-stream",
                                  {"X-Scan-Id": str(sid), "X-From": str(start)})
            if u.path == "/truth":
                with runner.lock:
                    tris = runner.scanner.scene.mesh_json()
                return self._send(200, json.dumps({"tris": tris}).encode(), "application/json")
            if u.path == "/live":
                persist = float(parse_qs(u.query).get("persist", ["3"])[0])
                pts = runner.live_points(max(0.05, min(6.0, persist)))
                return self._send(200, np.ascontiguousarray(pts, "<f4").tobytes(), "application/octet-stream")
            if u.path == "/actors":
                return self._send(200, json.dumps({"tris": runner.actor_mesh()}).encode(), "application/json")
            if u.path == "/config":
                return self._send(200, json.dumps(runner.config()).encode(), "application/json")
            if u.path == "/scan.ply":
                pts, _ = runner.points(0, limit=10 ** 9)
                return self._send(200, ply_bytes(pts), "application/octet-stream",
                                  {"Content-Disposition": 'attachment; filename="comb_room.ply"'})
            self._send(404, b"not found", "text/plain")

        def do_POST(self):
            if urlparse(self.path).path != "/api/cmd":
                return self._send(404, b"not found", "text/plain")
            n = int(self.headers.get("Content-Length", 0))
            try:
                runner.command(json.loads(self.rfile.read(n) or b"{}"))
                self._send(200, b'{"ok":true}', "application/json")
            except Exception as e:
                self._send(400, json.dumps({"ok": False, "error": str(e)}).encode(), "application/json")
    return H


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
    s = Scanner(args.scene, args.sensor, seed=args.seed, people=args.people, effects=not args.no_effects,
                software=not args.v1)
    s.start()
    while s.status != "done":
        s.advance(1.0)
    st = s.stats()
    m = measure_room(s.points[:s.n], tuple(s.scene.device))
    f = lambda v: "n/a" if v is None else f"{v:.3f}"
    print(f"COMB simulated scan: {s.scene.name}")
    print(f"  sensor                      {st['sensor']['name']} ({st['sensor']['price']})")
    print(f"  scan time (real hardware)   {st['total_s'] / 60:.1f} min")
    print(f"  points                      {st['points']:,}")
    print(f"  missing returns             {st['dropout_pct']:.1f} %")
    print(f"  range noise                 {st['range_noise_mm']:.1f} mm RMS")
    print(f"  artefacts                   {st['artefacts']}")
    if m:
        print(f"  measured room (W x L x H)   {f(m.get('width'))} x {f(m.get('length'))} x {f(m.get('height'))} m")
    if s.scene.truth:
        t = s.scene.truth
        print(f"  true room                   {t['width']:.3f} x {t['length']:.3f} x {t['height']:.3f} m")
    if args.ply:
        with open(args.ply, "wb") as fh:
            fh.write(ply_bytes(s.points[:s.n]))
        print(f"  point cloud saved to {args.ply}")


def main():
    ap = argparse.ArgumentParser(description="KAlintech COMB (simulation)")
    ap.add_argument("--port", type=int, default=8001)
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--speed", type=float, default=1.0, help="1 = real time (~3 min scan)")
    ap.add_argument("--autostart", action="store_true")
    ap.add_argument("--headless", action="store_true")
    ap.add_argument("--ply", help="with --headless: save the point cloud here")
    ap.add_argument("--scene", default="house", help="a file in scenes/ (" + ", ".join(list_scenes()) + ")")
    ap.add_argument("--sensor", default="stl19p", help="a file in sensors/ (" + ", ".join(list_sensors()) + ")")
    ap.add_argument("--people", action="store_true", help="someone walks through during the scan")
    ap.add_argument("--v1", action="store_true", help="without our v2 software (range boost + clean-up), to compare")
    ap.add_argument("--no-effects", action="store_true", help="ideal sensor: no glass/mirror/edge artefacts")
    ap.add_argument("--ocellus", help="use a real OCELLUS 2 lidar: serial port, 'auto', or 'emulate:studio' (pretend one)")
    ap.add_argument("--ocellus-calib", help="OCELLUS 2 calibration file (default ocellus_calib.json)")
    args = ap.parse_args()
    if args.headless:
        return headless(args)
    link = None
    if args.ocellus:
        from ocellus.link import open_link
        emu = args.ocellus.split(":", 1)[1] if args.ocellus.startswith("emulate") and ":" in args.ocellus else ("studio" if args.ocellus == "emulate" else None)
        link = open_link(None if args.ocellus in ("auto",) or emu else args.ocellus, emu, speed=args.speed if emu else 1.0)
        if emu and not args.ocellus_calib:
            args.ocellus_calib = os.path.join(os.path.dirname(ROOT), "ocellus", "ocellus_calib_emulator.json")
        print(f"OCELLUS 2 lidar: {link.port}")
    runner = Runner(seed=args.seed, speed=args.speed, scene=args.scene, sensor=args.sensor, people=args.people,
                    ocellus_link=link, ocellus_calib=args.ocellus_calib)
    if args.autostart:
        runner.scanner.start()
    threading.Thread(target=runner.loop, daemon=True).start()
    srv = ThreadingHTTPServer((args.host, args.port), make_handler(runner))
    srv.daemon_threads = True
    print(f"KAlintech COMB live:  http://localhost:{args.port}   (other devices: http://{lan_ip()}:{args.port})")
    print("Ctrl+C to stop")
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        runner._stop = True
        print("\nstopped")
        sys.exit(0)


if __name__ == "__main__":
    main()
