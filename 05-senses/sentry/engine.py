"""Ties the system together: world -> sensor -> tracker -> threat -> mount, plus scoring.

The sensor is just an object with .scan(...) returning Detections, so the simulated one can
later be swapped for the real LD2450 driver without touching anything else.
"""
from collections import deque
import csv
import math
import time
import numpy as np

from .sim import SimSensor, build_scenario, make_intruder, SCENARIOS
from .tracker import Tracker, Track
from .threat import ThreatConfig, assess, hold_level
from .mount import PanMount

MOUNT_SUBSTEPS = 10          # mount control runs 10x faster than the sensor (100 Hz at 10 Hz scans)
LEAD_S = 0.10                # aim this far ahead to cover sensor + processing latency

# (process noise q, hits needed out of 5 to confirm) - picked with tools/sweep.py over 5 seeds
TUNING = {
    "room": (0.5, 4),
    "intruder": (0.5, 4),
    "crossing": (0.5, 4),
    "busy": (8.0, 4),
}


class Rolling:
    """Root-mean-square over a time window."""
    def __init__(self, window):
        self.window = window
        self.q = deque()

    def add(self, t, v):
        self.q.append((t, v))
        while self.q and self.q[0][0] < t - self.window:
            self.q.popleft()

    def rms(self):
        if not self.q:
            return None
        return math.sqrt(sum(v * v for _, v in self.q) / len(self.q))


class Engine:
    def __init__(self, scenario="intruder", seed=1, csv_path=None):
        self.csv_path = csv_path
        self._csv_file = None
        self._csv = None
        self.load(scenario, seed)

    # ------------------------------------------------------------ setup
    def load(self, scenario, seed=None):
        if seed is not None:
            self.seed = seed
        self.scenario = scenario
        self.rng = np.random.default_rng(self.seed)
        cfg, spawns, zone = build_scenario(scenario)
        self.sensor = SimSensor(cfg, self.rng)
        self.pending = sorted(spawns, key=lambda s: s[0])
        self.targets = []
        self.threat_cfg = ThreatConfig(zone_radius=zone, max_range=cfg.max_range,
                                       v_ref=1.5 if cfg.max_range <= 8 else 4.0)
        q, confirm = TUNING.get(scenario, (0.5, 4))
        small = cfg.max_range <= 8
        self.tracker = Tracker(q=q, confirm_hits=confirm, coverage=self.sensor.covers,
                               oov_walk=0.5 if small else 2.0,
                               amb_dist=1.0 if small else 2.0,
                               stitch_base=1.0 if small else 2.0,
                               stitch_speed=2.0 if small else 6.0,
                               stitch_max=2.5 if small else 8.0)
        Track._uid = iter(range(1, 10 ** 9))
        self.mount = PanMount(limit_deg=cfg.fov_deg / 2 + 5)
        self.t = 0.0
        self.dt = 1.0 / cfg.rate_hz
        self.last_dets = []
        self.locked_uid = None        # user lock
        self.aim_uid = None           # what the mount is following
        self.events = deque(maxlen=80)
        self.seq = 0
        self._next_tid = 100
        self.match_dist = max(0.6, 0.05 * cfg.max_range)
        # scoring
        self.raw_err = Rolling(5.0)
        self.trk_err = Rolling(5.0)
        self.series = deque(maxlen=150)
        self._last_series_t = -1.0
        self.id_changes = 0
        self.truth_to_track = {}
        self.false_tracks = set()
        self.coverage_n = 0
        self.coverage_hit = 0
        self.aim_scans = 0
        self.on_target_scans = 0
        self.proc_ms = 0.0
        self.scans = 0
        self.clutter_seen = 0
        self.log("info", f"Scenario '{scenario}': {SCENARIOS[scenario]}")
        self._open_csv()

    def _open_csv(self):
        if not self.csv_path:
            return
        if self._csv_file:
            self._csv_file.close()
        self._csv_file = open(self.csv_path, "w", newline="")
        self._csv = csv.writer(self._csv_file)
        self._csv.writerow(["t", "track", "x", "y", "vx", "vy", "range", "az_deg", "closing",
                            "t_cpa", "d_cpa", "score", "level", "mount_deg", "mount_err_deg", "aimed"])

    def log(self, level, msg):
        self.seq += 1
        self.events.append({"seq": self.seq, "t": round(self.t, 1), "level": level, "msg": msg})

    # ------------------------------------------------------------ commands
    def command(self, cmd, **kw):
        if cmd == "scenario":
            self.load(kw["name"], kw.get("seed", self.seed))
        elif cmd == "reset":
            self.load(self.scenario, self.seed + 1)
        elif cmd == "lock":
            uid = kw.get("uid")
            self.locked_uid = uid
            trk = self._by_uid(uid)
            self.log("info", f"Operator lock on {trk.label}" if trk else "Lock released: auto (highest threat)")
        elif cmd == "spawn":
            self._next_tid += 1
            tgt = make_intruder(self._next_tid, self.sensor.cfg, self.rng, self.threat_cfg.zone_radius)
            self.targets.append(tgt)
            self.log("info", "Simulated intruder spawned")
        elif cmd == "noise":
            self.sensor.noise_scale = float(kw["scale"])
            self.log("info", f"Sensor noise x{self.sensor.noise_scale:.1f}")
        else:
            raise ValueError(cmd)

    def _by_uid(self, uid):
        for t in self.tracker.tracks:
            if t.uid == uid:
                return t
        return None

    # ------------------------------------------------------------ main step
    def step(self):
        dt = self.dt
        self.t += dt
        while self.pending and self.pending[0][0] <= self.t:
            self.targets.append(self.pending.pop(0)[1])
        for tgt in self.targets:
            tgt.step(dt, self.rng, self.targets)
        self.targets = [t for t in self.targets if t.alive]

        dets = self.sensor.scan(self.targets)
        self.last_dets = dets
        self.scans += 1

        t0 = time.perf_counter()
        events = self.tracker.step(dets, self.t, dt)
        for lvl, msg in events:
            self.log(lvl, msg)
        confirmed = [k for k in self.tracker.confirmed() if not k.out_of_view]
        held = [k for k in self.tracker.confirmed() if k.out_of_view]
        for trk in held:
            if trk.threat:
                trk.threat = dict(trk.threat, level="LOW", score=0.0, reasons=["out of view - ID held"])
        for trk in confirmed:
            x, y, vx, vy = trk.kf.x
            new = assess(x, y, vx, vy, self.threat_cfg)
            old = trk.threat["level"] if trk.threat else "LOW"
            new["level"] = hold_level(new["score"], old, self.threat_cfg)
            if new["level"] == "HIGH" and old != "HIGH":
                self.log("alert", f"{trk.label} HIGH THREAT: " + "; ".join(new["reasons"]))
            elif new["level"] == "MEDIUM" and old == "LOW":
                self.log("warn", f"{trk.label} raised to MEDIUM: " + "; ".join(new["reasons"]))
            elif old == "HIGH" and new["level"] != "HIGH":
                self.log("info", f"{trk.label} downgraded to {new['level']}")
            trk.threat = new
        self._aim(confirmed)
        self.proc_ms = (time.perf_counter() - t0) * 1000.0

        self._score(dets, confirmed + held)
        self._write_csv(confirmed)

    def _aim(self, confirmed):
        if self.locked_uid is not None and self._by_uid(self.locked_uid) is None:
            self.log("warn", "Locked track lost: back to auto")
            self.locked_uid = None
        target = self._by_uid(self.locked_uid) if self.locked_uid is not None else None
        if target is None and confirmed:
            best = max(confirmed, key=lambda k: k.threat["score"])
            current = self._by_uid(self.aim_uid)
            # hysteresis: don't flick between two similar threats
            if current is not None and current.status == "confirmed" and \
                    best.threat["score"] < current.threat["score"] + 10:
                best = current
            target = best
        new_uid = target.uid if target else None
        if new_uid != self.aim_uid and target is not None:
            self.log("info", f"Mount slewing to {target.label}")
        self.aim_uid = new_uid

        sub = self.dt / MOUNT_SUBSTEPS
        for i in range(MOUNT_SUBSTEPS):
            if target is None:
                self.mount.step(0.0, 0.0, sub)
                continue
            x, y, vx, vy = target.kf.predicted_state(LEAD_S + i * sub)
            r2 = max(x * x + y * y, 1e-6)
            az = math.degrees(math.atan2(x, y))
            az_rate = math.degrees((vx * y - x * vy) / r2)
            self.mount.step(az, az_rate, sub)
        if target is not None:
            self.aim_scans += 1
            self.on_target_scans += self.mount.on_target()

    def _score(self, dets, confirmed):
        """Compare against truth. Only possible in simulation - it's how we prove it works."""
        truth = {t.tid: t for t in self.targets}
        for d in dets:
            if d.truth_id is None:
                self.clutter_seen += 1
            elif d.truth_id in truth:
                tp = truth[d.truth_id].pos
                self.raw_err.add(self.t, math.hypot(d.x - tp[0], d.y - tp[1]))
        # one-to-one matching, closest pairs first (a truth target can only own one track)
        pairs = []
        visible = [k for k in confirmed if not k.out_of_view]   # held tracks claim nothing is there
        for trk in visible:
            trk.confirmed_scans += 1
            trk.truth_id = None
            for tid, tg in truth.items():
                dd = math.hypot(trk.kf.x[0] - tg.pos[0], trk.kf.x[1] - tg.pos[1])
                if dd < self.match_dist:
                    pairs.append((dd, tid, trk))
        # sticky: if last scan's pairing is still within range, keep it (standard MOT scoring rule)
        pairs.sort(key=lambda p: (self.truth_to_track.get(p[1]) != p[2].id, p[0]))
        matched_truth, matched_trk = set(), set()
        for dd, tid, trk in pairs:
            if tid in matched_truth or trk.uid in matched_trk:
                continue
            matched_truth.add(tid)
            matched_trk.add(trk.uid)
            trk.truth_id = tid
            trk.matched_scans += 1
            self.trk_err.add(self.t, dd)
            prev = self.truth_to_track.get(tid)
            if prev is not None and prev != trk.id:      # the ID the operator sees
                self.id_changes += 1
            self.truth_to_track[tid] = trk.id
        for trk in visible:
            if trk.confirmed_scans >= 10 and trk.matched_scans / trk.confirmed_scans < 0.5:
                self.false_tracks.add(trk.uid)
        for tid, tg in truth.items():
            if self.sensor.in_view(*tg.pos):
                self.coverage_n += 1
                self.coverage_hit += tid in matched_truth
        if self.t - self._last_series_t >= 0.5:
            self._last_series_t = self.t
            self.series.append((round(self.t, 1), self.raw_err.rms(), self.trk_err.rms()))

    def _write_csv(self, confirmed):
        if not self._csv:
            return
        for trk in confirmed:
            th = trk.threat
            x, y, vx, vy = trk.kf.x
            self._csv.writerow([f"{self.t:.2f}", trk.label, f"{x:.3f}", f"{y:.3f}", f"{vx:.3f}", f"{vy:.3f}",
                                f"{th['range']:.3f}", f"{th['az_deg']:.2f}", f"{th['closing']:.3f}",
                                f"{th['t_cpa']:.2f}", f"{th['d_cpa']:.3f}", th["score"], th["level"],
                                f"{self.mount.angle:.2f}", f"{self.mount.error:.2f}",
                                int(trk.uid == self.aim_uid)])

    def close(self):
        if self._csv_file:
            self._csv_file.close()

    # ------------------------------------------------------------ output
    def stats(self):
        raw, trk = self.raw_err.rms(), self.trk_err.rms()
        return {
            "scans": self.scans,
            "raw_rmse": raw, "trk_rmse": trk,
            "improvement": (1 - trk / raw) * 100 if raw and trk else None,
            "id_changes": self.id_changes,
            "false_tracks": len(self.false_tracks),
            "coverage": 100 * self.coverage_hit / self.coverage_n if self.coverage_n else None,
            "on_target": 100 * self.on_target_scans / self.aim_scans if self.aim_scans else None,
            "proc_ms": self.proc_ms,
            "clutter": self.clutter_seen,
        }

    def snapshot(self, show_truth=True):
        R = lambda v, n=2: None if v is None else round(float(v), n)
        cfg = self.sensor.cfg
        tracks = []
        for trk in self.tracker.tracks:
            x, y, vx, vy = trk.kf.x
            a, b, ang = trk.kf.position_ellipse()
            d = {"uid": trk.uid, "label": trk.label, "status": trk.status,
                 "x": R(x), "y": R(y), "vx": R(vx), "vy": R(vy),
                 "ell": [R(a, 3), R(b, 3), R(ang, 3)],
                 "trail": [[R(p[0]), R(p[1])] for p in list(trk.trail)[::2]],
                 "coasting": trk.misses > 0 or trk.out_of_view, "oov": trk.out_of_view}
            if trk.status == "confirmed" and trk.threat:
                th = trk.threat
                d["threat"] = {k: (R(v) if isinstance(v, float) else v) for k, v in th.items()}
            tracks.append(d)
        stats = {k: (R(v, 3) if isinstance(v, float) else v) for k, v in self.stats().items()}
        return {
            "t": R(self.t, 1), "scenario": self.scenario, "scenarios": SCENARIOS,
            "sensor": {"name": cfg.name, "max_range": cfg.max_range, "fov": cfg.fov_deg,
                       "rate": cfg.rate_hz, "max_reports": cfg.max_reports,
                       "noise": self.sensor.noise_scale},
            "zone": self.threat_cfg.zone_radius,
            "dets": [[R(d.x), R(d.y)] for d in self.last_dets],
            "truth": [[R(t.pos[0]), R(t.pos[1]), t.kind] for t in self.targets] if show_truth else [],
            "tracks": tracks,
            "mount": {"angle": R(self.mount.angle), "cmd": R(self.mount.cmd_angle),
                      "err": R(self.mount.error), "on_target": self.mount.on_target(),
                      "beam": self.mount.beam_deg, "aim_uid": self.aim_uid,
                      "locked_uid": self.locked_uid, "steps": self.mount.steps()},
            "stats": stats,
            "series": list(self.series),
            "events": list(self.events),
        }
