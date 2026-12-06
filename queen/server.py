#!/usr/bin/env python3
"""KAlintech QUEEN - radar + lidar fusion, live 3D view (simulation).

    python3 queen/server.py                      # open http://localhost:8002
    python3 queen/server.py --sensor unitree_l2
    python3 queen/server.py --headless --seconds 120     # score it, no browser

SENTRY's radar finds and tracks things. It aims COMB's lidar at them. The lidar's
shape says HUMAN or DOG, and what they're doing.
"""
import os
import sys
_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))   # repo root, so 'import queen' works
sys.path[:] = [p for p in sys.path if os.path.abspath(p or ".") != os.path.dirname(os.path.abspath(__file__))]
sys.path.insert(0, _ROOT)

import argparse
import json
import os
import sys
import threading
import time
from http.server import ThreadingHTTPServer, BaseHTTPRequestHandler
from urllib.parse import urlparse, parse_qs

import numpy as np

from queen.engine import Iris, load_map, DT
from comb.scanner import list_sensors, load_sensor
from comb.scenes import list_scenes, load_scene
from comb.analysis import voxel_downsample
from comb.server import lan_ip

ROOT = os.path.dirname(os.path.abspath(__file__))
WEB = os.path.join(ROOT, "web")
VENDOR = os.path.join(os.path.dirname(ROOT), "shared", "vendor")
ACTIONS = {"human": ["routine", "walk", "stand", "sit", "off"], "dog": ["routine", "walk", "sit", "lie", "off"]}


class Runner:
    def __init__(self, scene="house", sensor="rplidar_c1", seed=1):
        self.lock = threading.Lock()
        self.opts = {"scene": scene, "sensor": sensor}
        self.seed = seed
        self.actions = {"human": "routine", "dog": "routine"}
        self.iris = None
        self.map_view = None
        self.run_id = 0
        self.mapping = 0.0
        self.paused = False
        self._stop = False
        self.step_ms = 0.0
        self._start()

    def _start(self):
        """Build (or load) the empty-room map in the background, then start fusing."""
        self.run_id += 1
        rid = self.run_id
        self.iris, self.map_view, self.mapping = None, None, 0.0
        opts, actions = dict(self.opts), dict(self.actions)

        def work():
            def prog(p):
                self.mapping = p
            pts = load_map(opts["scene"], opts["sensor"], seed=1, progress=prog)
            ir = Iris(opts["scene"], opts["sensor"], seed=self.seed, actions=actions, map_pts=pts)
            view = np.ascontiguousarray(voxel_downsample(pts, 0.05)[:, :3], "<f4")
            with self.lock:
                if rid == self.run_id:
                    self.iris, self.map_view, self.mapping = ir, view, 1.0
        threading.Thread(target=work, daemon=True).start()

    def loop(self):
        nxt = time.perf_counter()
        while not self._stop:
            with self.lock:
                if self.iris is not None and not self.paused:
                    t0 = time.perf_counter()
                    self.iris.step()
                    self.step_ms = 0.9 * self.step_ms + 0.1 * (time.perf_counter() - t0) * 1000
            nxt += DT
            time.sleep(max(0.0, nxt - time.perf_counter()))
            if time.perf_counter() - nxt > 1.0:          # can't keep up: don't try to catch up forever
                nxt = time.perf_counter()

    def config(self):
        return {"scenes": [{"key": k, "name": load_scene(k).name} for k in list_scenes()],
                "sensors": [{"key": k, "name": load_sensor(k)["name"], "price": load_sensor(k).get("price", "")}
                            for k in list_sensors()],
                "actions": ACTIONS}

    def command(self, b):
        cmd = b.get("cmd")
        with self.lock:
            if cmd == "actor":
                who, action = b["who"], b["action"]
                if action not in ACTIONS.get(who, []):
                    raise ValueError("unknown actor/action")
                self.actions[who] = action
                if self.iris:
                    self.iris.set_action(who, action)
            elif cmd == "lock":
                if self.iris:
                    self.iris.lock(b.get("uid"))
            elif cmd == "pause":
                self.paused = not self.paused
            elif cmd == "reset":
                for k in ("scene", "sensor"):
                    if k in b:
                        self.opts[k] = b[k]
                if self.opts["scene"] not in list_scenes() or self.opts["sensor"] not in list_sensors():
                    raise ValueError("unknown scene or sensor")
                self.seed += 1
                self._start()
            else:
                raise ValueError(f"unknown command {cmd}")

    def state(self):
        with self.lock:
            base = {"run_id": self.run_id, "opts": self.opts, "actions": self.actions, "paused": self.paused,
                    "step_ms": round(self.step_ms, 1)}
            if self.iris is None:
                return dict(base, status="mapping", mapping=round(self.mapping, 3))
            st = self.iris.state()
            st.update(base, status="paused" if self.paused else "live", device=self.iris.dev.tolist(),
                      events=list(self.iris.events)[-14:], map_points=int(len(self.map_view)))
            return st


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

        def _bin(self, arr, extra=None):
            self._send(200, np.ascontiguousarray(arr, "<f4").tobytes(), "application/octet-stream", extra)

        def do_GET(self):
            u = urlparse(self.path)
            q = parse_qs(u.query)
            if u.path in ("/", "/index.html"):
                return self._file(os.path.join(WEB, "queen.html"), "text/html; charset=utf-8")
            if u.path == "/vendor/three.module.min.js":
                return self._file(os.path.join(VENDOR, "three.module.min.js"), "text/javascript")
            if u.path == "/state":
                return self._send(200, json.dumps(runner.state()).encode(), "application/json")
            if u.path == "/config":
                return self._send(200, json.dumps(runner.config()).encode(), "application/json")
            if u.path == "/map":
                with runner.lock:
                    m, rid = runner.map_view, runner.run_id
                return self._bin(m if m is not None else np.zeros((0, 3)), {"X-Run-Id": str(rid)})
            if u.path == "/live":
                persist = max(0.1, min(5.0, float(q.get("persist", ["2"])[0])))
                with runner.lock:
                    pts = runner.iris.tagged_points(persist) if runner.iris else np.zeros((0, 5))
                return self._bin(pts)
            if u.path == "/actors":
                with runner.lock:
                    tris = runner.iris.live.cast.mesh_json() if runner.iris else []
                return self._send(200, json.dumps({"tris": tris}).encode(), "application/json")
            if u.path == "/truth":
                with runner.lock:
                    tris = runner.iris.scene.mesh_json() if runner.iris else []
                return self._send(200, json.dumps({"tris": tris}).encode(), "application/json")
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


def headless(args):
    print(f"QUEEN headless: {args.scene}, {args.sensor}, {args.seconds:.0f} s (building the room map first...)")
    ir = Iris(args.scene, args.sensor, seed=args.seed, map_pts=load_map(args.scene, args.sensor))
    t0 = time.perf_counter()
    for _ in range(int(args.seconds / DT)):
        ir.step()
    for e in ir.events:
        print(f"  {e['t']:6.1f}s  {e['msg']}")
    m = ir.metrics()
    f = lambda v, d=1: "n/a" if v is None else f"{v:.{d}f}"
    print(f"\n  label correct          {f(m['accuracy_pct'])} %   (bodies apart: {f(m['accuracy_apart_pct'])} %)")
    print(f"  tracks with a label    {f(m['decided_pct'])} % of the time")
    print(f"  time to identify       {m['time_to_id_s']}")
    print(f"  lidar aim error        {f(m['cue_err_deg'], 2)} deg (median)")
    print(f"  compute                {time.perf_counter() - t0:.1f} s for {args.seconds:.0f} s")


def main():
    ap = argparse.ArgumentParser(description="KAlintech QUEEN (simulation)")
    ap.add_argument("--port", type=int, default=8002)
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--scene", default="house", help=", ".join(list_scenes()))
    ap.add_argument("--sensor", default="rplidar_c1", help=", ".join(list_sensors()))
    ap.add_argument("--headless", action="store_true")
    ap.add_argument("--seconds", type=float, default=120)
    args = ap.parse_args()
    if args.headless:
        return headless(args)
    runner = Runner(args.scene, args.sensor, args.seed)
    threading.Thread(target=runner.loop, daemon=True).start()
    srv = ThreadingHTTPServer((args.host, args.port), make_handler(runner))
    srv.daemon_threads = True
    print(f"KAlintech QUEEN live:  http://localhost:{args.port}   (other devices: http://{lan_ip()}:{args.port})")
    print("first run builds the room map (about 10 s), then it's cached in .cache/")
    print("Ctrl+C to stop")
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        runner._stop = True
        print("\nstopped")
        sys.exit(0)


if __name__ == "__main__":
    main()
