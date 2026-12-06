"""QUEEN: one picture from two sensors.

    radar (SENTRY)  ->  where things are and how they move, 10x a second, through clutter
    lidar (COMB)   ->  what shape they are, but only where it is pointed

Loop (every 0.1 s radar scan):
    1. the simulated radar reports the human / dog (noisy, missed, merged, clutter)
    2. SENTRY's tracker turns reports into tracks (T1, T2 ...)
    3. the scheduler picks which track the lidar should look at and cues it there
    4. lidar points that are not part of the mapped room are foreground; each is given
       to the nearest track (motion-compensated with the track's velocity)
    5. the height profile of each track's points says HUMAN or DOG (and the pose)

The lidar is aimed only by radar tracks, never by the simulator's truth. Truth is used
only to score how well it works.
"""
from collections import deque
import math
import os

import numpy as np

from sentry.sim import SensorConfig, Detection, polar_cov
from sentry.tracker import Tracker, Track
from comb.scanner import Scanner, Live, load_sensor
from comb.scenes import load_scene
from .background import Background

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CACHE = os.path.join(ROOT, ".cache")
DT = 0.1                        # radar scan period

# 24 GHz radar like the HLK-LD2450. Rated 6 m; 7 m assumed so the far sofa is in range.
RADAR = SensorConfig(name="LD2450-class 24 GHz radar", max_range=7.0, min_range=0.3, fov_deg=120.0,
                     range_sigma=0.08, az_sigma_deg=1.5, vr_sigma=0.10, pd=0.92,
                     clutter_per_scan=0.3, max_reports=3, rate_hz=10.0)
# detection probability: a dog is a much smaller radar target than a person, and anything
# keeping still is harder to see (only breathing moves)
PD = {("human", True): 0.93, ("human", False): 0.85, ("dog", True): 0.82, ("dog", False): 0.62}
DOG_MAX_RANGE = 5.0
MERGE_DR, MERGE_DAZ = 0.45, math.radians(8.0)   # closer than this: the radar sees one blob

# classifier
H_SPLIT = 1.12                  # m: tallest point above this = person (a sitting adult is ~1.3 m)
WINDOW_S = 1.2                  # lidar points used per update (near targets)
WINDOW_MAX_S = 3.0              # far targets: fewer points land on them, so look back longer (v2 software)
ASSIGN_R = 0.5                  # m around a track
TOUCH = 1.1                     # m: two tracks closer than this -> don't trust whose points are whose
MIN_PTS = 12
DECIDE = 0.85                   # probability needed to call it


def _sig(x):
    return 1.0 / (1.0 + math.exp(-x))


def denoise(pts, cell=0.1, min_n=4):
    """Drop isolated points (lidar 'flying pixels' smeared along the beam behind an edge).
    Real surfaces give dense clumps; a point needs min_n points (itself included) in its 3x3x3 cells."""
    if len(pts) < min_n:
        return np.zeros(len(pts), bool)
    k = np.floor(pts[:, :3] / cell).astype(np.int64) + 4096
    key = (k[:, 0] << 26) | (k[:, 1] << 13) | k[:, 2]
    uk, cnt = np.unique(key, return_counts=True)
    tot = np.zeros(len(pts), np.int64)
    for dx in (-1, 0, 1):
        for dy in (-1, 0, 1):
            for dz in (-1, 0, 1):
                q = key + (dx << 26) + (dy << 13) + dz
                i = np.searchsorted(uk, q)
                i[i >= len(uk)] = 0
                tot += np.where(uk[i] == q, cnt[i], 0)
    return tot >= min_n


class RadarSim:
    def __init__(self, cfg, rng, device_xy):
        self.cfg, self.rng, self.dev = cfg, rng, np.asarray(device_xy, float)

    def in_view(self, rel, max_range=None):
        r = float(np.hypot(*rel))
        az = math.degrees(math.atan2(rel[0], rel[1]))
        return self.cfg.min_range <= r <= (max_range or self.cfg.max_range) and abs(az) <= self.cfg.fov_deg / 2

    def covers(self, x, y, margin_deg=8.0, margin_r=0.3, edge=False):
        if edge:
            margin_deg, margin_r = margin_deg * 2.5, margin_r * 2.5
        r = math.hypot(x, y)
        az = abs(math.degrees(math.atan2(x, y)))
        c = self.cfg
        return c.min_range + margin_r <= r <= c.max_range - margin_r and az <= c.fov_deg / 2 - margin_deg

    def scan(self, targets):
        """targets: list of (truth_id, kind, world_pos, world_vel). Returns Detections in the radar frame."""
        c, rng = self.cfg, self.rng
        sr, saz, svr = c.range_sigma, math.radians(c.az_sigma_deg), c.vr_sigma
        seen = []
        for tid, kind, pos, vel in targets:
            rel = np.asarray(pos, float) - self.dev
            if not self.in_view(rel, DOG_MAX_RANGE if kind == "dog" else None):
                continue
            r = float(np.hypot(*rel))
            seen.append((r, math.atan2(rel[0], rel[1]), float(rel @ vel) / max(r, 1e-9), tid, kind,
                         float(np.hypot(*vel)) > 0.15))
        seen.sort(key=lambda s: (s[4] != "human", s[0]))           # people first: stronger echo
        kept = []
        for s in seen:                                              # two bodies too close = one report
            if any(abs(s[0] - k[0]) < MERGE_DR and abs(s[1] - k[1]) < MERGE_DAZ for k in kept):
                continue
            kept.append(s)
        dets = []
        for r, az, vr, tid, kind, moving in kept:
            if rng.random() > PD[(kind, moving)]:
                continue
            rr, aa = r + rng.normal(0, sr), az + rng.normal(0, saz)
            dets.append(self._make(rr, aa, vr + rng.normal(0, svr), sr, saz, svr, tid))
        for _ in range(rng.poisson(c.clutter_per_scan)):
            rr = rng.uniform(c.min_range, c.max_range)
            aa = math.radians(rng.uniform(-c.fov_deg / 2, c.fov_deg / 2))
            dets.append(self._make(rr, aa, rng.normal(0, 0.3), sr, saz, svr, None))
        if c.max_reports is not None and len(dets) > c.max_reports:
            dets.sort(key=lambda d: d.r)
            dets = dets[:c.max_reports]
        return dets

    @staticmethod
    def _make(r, az, vr, sr, saz, svr, tid):
        return Detection(x=r * math.sin(az), y=r * math.cos(az), r=r, az=az, vr=vr,
                         R=polar_cov(r, az, sr, saz), vr_var=svr ** 2, truth_id=tid)


class Ident:
    """What the lidar has worked out about one radar track."""

    def __init__(self, t):
        self.L = 0.0               # log-odds: + = human, - = dog
        self.h = None              # smoothed height of the tallest part (m)
        self.n = 0                 # lidar points on it in the last window
        self.looks = 0
        self.first_t = t
        self.last_look = -1e9
        self.decided_t = None
        self.label = "checking"
        self.pose = "-"
        self.gone_t = None
        self.pos = None
        self.said = None           # last label announced
        self.contra = 0            # strong looks in a row that disagree with the label
        self.recheck_until = -1.0  # just passed close to another track: re-check quickly
        self.blind = 0.0           # seconds the lidar was aimed at it and saw nothing
        self.strong_t = None       # last clear look (time, and +1 human-shaped / -1 dog-shaped)
        self.strong_sign = 0

    @property
    def p_human(self):
        return _sig(self.L)


def _cast_targets(cast, prev, dt):
    out = []
    for i, a in enumerate(cast.actors):
        if a.action == "off":
            continue
        pos = np.array(a.pos, float)
        vel = (pos - prev[a.name]) / dt if a.name in prev else np.zeros(2)
        out.append((i + 1, a.kind, pos, vel))
    return out


def load_map(scene, sensor, seed=1, progress=None):
    """Empty-room map from COMB (cached on disk: it takes a few seconds to simulate)."""
    os.makedirs(CACHE, exist_ok=True)
    path = os.path.join(CACHE, f"map_{scene}_{sensor}_{seed}.npy")
    if os.path.exists(path):
        return np.load(path)
    s = Scanner(scene, sensor, seed=seed)
    s.start()
    while s.status != "done":
        s.advance(s.total_time / 50)
        if progress:
            progress(s.progress)
    pts = s.points[:s.n].copy()
    np.save(path, pts)
    return pts


class Iris:
    def __init__(self, scene="house", sensor="rplidar_c1", seed=1, actions=None, map_pts=None):
        self.scene_key, self.sensor_key, self.seed = scene, sensor, seed
        self.scene = load_scene(scene)
        self.sp = load_sensor(sensor)
        self.actions = dict(actions or {"human": "routine", "dog": "routine"})
        self.map_pts = map_pts
        self.bg = Background(map_pts) if map_pts is not None else None
        self.rng = np.random.default_rng(seed + 77)
        self.dev = np.asarray(self.scene.device, float)
        self.radar = RadarSim(RADAR, self.rng, self.dev[:2])
        Track._uid = iter(range(1, 10 ** 9))
        self.tracker = Tracker(q=0.5, confirm_hits=4, coverage=self.radar.covers, oov_walk=0.5,
                               amb_dist=1.0, stitch_base=1.0, stitch_speed=2.0, stitch_max=2.5)
        self.live = Live(self.scene, sensor, seed=seed, actions=self.actions, mode="cued")
        self.t = 0.0
        self.ids = {}                  # public track id (T1 -> 1) -> Ident. 'uid' below = public id too
        self.prev = {}                 # actor name -> last position (for radar doppler)
        self.dets = []
        self.cue_uid = None
        self.cue_since = 0.0
        self.lock_uid = None
        self.events = deque(maxlen=60)
        self.seq = 0
        # scoring (truth only)
        self.score = {k: 0 for k in ("correct", "wrong", "checking", "apart_correct", "apart_wrong", "apart_checking")}
        self.first_track_t = {}
        self.classify_t = {}
        self.cue_err = deque(maxlen=600)
        self.close = {}                # (id, id) -> last time those two tracks were touching
        self.swap_fix = True           # v2 software: undo radar track swaps, longer look-back for far targets
        self.swaps_fixed = 0

    # -------------------------------------------------------------- helpers
    def log(self, level, msg):
        self.seq += 1
        self.events.append({"seq": self.seq, "t": round(self.t, 1), "level": level, "msg": msg})

    def set_action(self, who, action):
        self.actions[who] = action
        self.live.cast.set_action(who, action)

    def lock(self, uid):
        self.lock_uid = uid
        trk = self._trk(uid)
        self.log("info", f"Lidar locked on {trk.label}" if trk else "Lidar back on auto")

    def _trk(self, uid):
        return next((k for k in self.tracker.tracks if k.id == uid and k.id is not None), None)

    def tracks(self):
        return [k for k in self.tracker.confirmed()]

    def world(self, trk, lead=0.0):
        x, y, vx, vy = trk.kf.x
        return np.array([x + vx * lead, y + vy * lead]) + self.dev[:2], np.array([vx, vy])

    # -------------------------------------------------------------- main step
    def step(self):
        self.live.advance(DT)
        self.t = round(self.t + DT, 6)
        cast = self.live.cast
        targets = _cast_targets(cast, self.prev, DT)
        self.prev = {a.name: np.array(a.pos, float) for a in cast.actors}
        self.dets = self.radar.scan(targets)
        for lvl, msg in self.tracker.step(self.dets, self.t, DT):
            if "repaired" not in msg:                     # routine SENTRY housekeeping: keep the log readable
                self.log(lvl, msg)
        live_ids = {k.id for k in self.tracker.tracks if k.id is not None}
        for u, v in list(self.ids.items()):              # keep what we knew for a while: tracks get repaired
            if u in live_ids:
                v.gone_t = None
            elif v.gone_t is None:
                v.gone_t = self.t
            elif self.t - v.gone_t > 5.0:
                del self.ids[u]
        for k in self.tracks():
            pos = self.world(k)[0]
            mine = self.ids.get(k.id)
            if mine is None or (mine.said is None and self.t - mine.first_t < 3.0):
                # the radar lost a track and started a new one on the same body: carry over what the lidar knew
                old = [(float(np.hypot(*(v.pos - pos))), u) for u, v in self.ids.items()
                       if v.gone_t is not None and v.pos is not None and v.label != "checking"]
                old = [o for o in old if o[0] < 1.5]
                if old:
                    u = min(old)[1]
                    idn = self.ids.pop(u)
                    idn.gone_t = None
                    self.ids[k.id] = idn
                    if idn.label != "checking":
                        self.log("info", f"{k.label} is T{u} again: still {idn.label.upper()}")
                elif mine is None:
                    self.ids[k.id] = Ident(self.t)
        if self.bg is not None:
            self._classify()
        self._schedule()
        self._score(targets)

    # -------------------------------------------------------------- lidar -> identity
    def _foreground(self, persist):
        r = self.live.recent(persist)
        if not len(r) or self.bg is None:
            return r[:0], r
        fg = ~self.bg.is_background(r[:, :3])
        fg &= r[:, 2] < 2.2
        f = r[fg]
        return f[denoise(f)], r

    def _assign(self, pts):
        """Nearest visible track for each foreground point, moved back to where the track
        was when the point was measured. Returns array of uids (-1 = nobody)."""
        trks = [k for k in self.tracks() if not k.out_of_view]
        owner = np.full(len(pts), -1)
        if not trks or not len(pts):
            return owner
        best = np.full(len(pts), ASSIGN_R)
        for k in trks:
            pos, vel = self.world(k)
            back = pos[None, :] - vel[None, :] * pts[:, 4:5]          # where it was 'age' seconds ago
            d = np.hypot(pts[:, 0] - back[:, 0], pts[:, 1] - back[:, 1])
            m = d < best
            owner[m], best[m] = k.id, d[m]
        return owner

    def _classify(self):
        pts, _ = self._foreground(WINDOW_S)
        owner = self._assign(pts)
        long_ids = set()
        if self.swap_fix:
            # far + keeping still + on its own: few points land on it, so look back up to 3 s.
            # (A separate, longer point set: denoising 3 s of points at once lets stray points survive,
            #  and looking back 3 s at something walking round corners mixes points up. Both measured.)
            for k in self.tracks():
                here = self.world(k)[0]
                rng = float(np.hypot(*(here - self.dev[:2])))
                if (rng > 3.5 and float(np.hypot(*k.kf.x[2:])) < 0.3
                        and all(float(np.hypot(*(self.world(o)[0] - here))) > 2.0 for o in self.tracks() if o is not k)):
                    long_ids.add(k.id)
        if long_ids:
            lpts, _ = self._foreground(WINDOW_MAX_S)
            lowner = self._assign(lpts)
        for k in self.tracks():
            idn = self.ids[k.id]
            if k.id in long_ids:
                rng = float(np.hypot(*(self.world(k)[0] - self.dev[:2])))
                win = min(WINDOW_MAX_S, WINDOW_S * (rng / 3.5) ** 2)
                mine = lpts[(lowner == k.id) & (lpts[:, 4] <= win)]
            else:
                mine = pts[owner == k.id]
            idn.n = len(mine)
            if len(mine) < MIN_PTS:
                idn.L *= 0.995                                     # slowly forget if never looked at
                # the lidar is pointed at it but sees nothing (out of its view, or the radar swapped
                # tracks onto something the lidar can't see): an old label can't be trusted
                aimed = self.sp["mode"] != "rotating_2d" or (k.id == self.cue_uid and self.t - self.cue_since > 0.8)
                idn.blind = idn.blind + DT if aimed else idn.blind
                if idn.blind > 3.0 and idn.label != "checking":
                    self.log("warn", f"{k.label}: lidar can't see it (out of its view?), label cleared")
                    idn.L, idn.label, idn.said, idn.pose, idn.h = 0.0, "checking", None, "-", None
                continue
            idn.blind = 0.0
            pos = self.world(k)[0]
            near = [o for o in self.tracks() if o is not k and float(np.hypot(*(self.world(o)[0] - pos))) < TOUCH]
            if near:
                idn.recheck_until = self.t + 4.0                   # the radar may swap them: look again after
                for o in near:
                    self.close[tuple(sorted((k.id, o.id)))] = self.t
                continue                                           # bodies touching: points could be either's
            h = float(np.percentile(mine[:, 2], 97))              # top of the body
            e = max(-4.0, min(4.0, (h - H_SPLIT) / 0.07)) * min(1.0, len(mine) / 40)
            # the radar sometimes swaps two tracks when they pass close. Then the lidar keeps seeing
            # the opposite shape: after 3 strong looks in a row, believe it straight away
            against = idn.label != "checking" and (e > 2.5) != (idn.label == "human") and abs(e) > 2.5 and len(mine) >= 25
            if against and self.swap_fix:
                # SWAP FIX: this track just passed close to a track carrying the label we're now seeing.
                # That's the classic radar swap: give the two tracks each other's identity at once.
                want = "human" if e > 0 else "dog"
                mine_was = idn.label

                def mutual(o):
                    q = self.ids.get(o.id)
                    # the partner must ALSO have just been seen as the shape this track was labelled:
                    # one odd look can be noise, two tracks each seeing the other's shape is a swap
                    return (q is not None and q.label == want and q.strong_t is not None and self.t - q.strong_t < 2.0
                            and q.strong_sign == (1 if mine_was == "human" else -1)
                            and self.t - self.close.get(tuple(sorted((k.id, o.id))), -1e9) < 6.0)
                partner = next((o for o in self.tracks() if o is not k and mutual(o)), None)
                if partner is not None:
                    self.ids[k.id], self.ids[partner.id] = self.ids[partner.id], idn
                    for x in (self.ids[k.id], self.ids[partner.id]):
                        x.contra, x.blind = 0, 0.0
                    self.close.pop(tuple(sorted((k.id, partner.id))), None)
                    self.swaps_fixed += 1
                    self.log("alert", f"radar swapped {k.label} and {partner.label} as they passed: lidar swapped them back "
                                      f"({k.label} = {want.upper()})")
                    continue
            if abs(e) > 2.5 and len(mine) >= 25:
                idn.strong_t, idn.strong_sign = self.t, (1 if e > 0 else -1)
            idn.contra = idn.contra + 1 if against else 0
            if idn.contra >= 3:
                idn.L, idn.h, idn.contra = 3.0 * (1 if e > 0 else -1), h, 0
            idn.h = h if idn.h is None else 0.75 * idn.h + 0.25 * h
            idn.L = max(-10.0, min(10.0, 0.97 * idn.L + 0.35 * e))
            idn.looks += 1
            idn.last_look = self.t
            idn.pos = mine[mine[:, 4] < 0.3, :2].mean(axis=0) if (mine[:, 4] < 0.3).sum() >= 5 else idn.pos
            if k.quality and idn.label != "checking":
                k.quality[-1] = True          # fusion: the lidar sees a body here, so it is not radar clutter
            p = idn.p_human
            label = "human" if p > DECIDE else "dog" if p < 1 - DECIDE else idn.label if idn.label != "checking" and abs(p - 0.5) > 0.2 else "checking"
            speed = float(np.hypot(*k.kf.x[2:]))
            hh = idn.h
            if label == "human":
                idn.pose = "walking" if speed > 0.4 else "standing" if hh > 1.5 else "sitting"
            elif label == "dog":
                idn.pose = "walking" if speed > 0.3 else "sitting" if hh > 0.6 else "lying down"
            else:
                idn.pose = "-"
            if label != "checking" and label != idn.said:
                took = self.t - idn.first_t
                self.log("alert" if idn.said else "info",
                         f"{k.label} is a {label.upper()} ({100 * max(p, 1 - p):.0f}%), {idn.pose}, {hh:.2f} m tall"
                         + (f", took {took:.1f} s" if idn.said is None else f" (was {idn.said.upper()})"))
                if idn.decided_t is None:
                    idn.decided_t = self.t
                idn.said = label
            idn.label = label

    # -------------------------------------------------------------- where should the lidar look
    def _schedule(self):
        cands = [k for k in self.tracks() if not k.out_of_view]
        cur = self._trk(self.cue_uid)
        if self.lock_uid is not None:
            lk = self._trk(self.lock_uid)
            if lk is None or lk.status != "confirmed":
                self.log("warn", "Locked track lost: lidar back on auto")
                self.lock_uid = None
            else:
                cur, cands = lk, [lk]
        if not cands:
            self.cue_uid = None
            self.live.set_cue(None, 0)
            return
        if self.lock_uid is None:
            def need(k):
                idn = self.ids[k.id]
                unsure = 1.0 if idn.label == "checking" or self.t < idn.recheck_until else 0.2
                return 2.0 * unsure + 0.4 * min(10.0, self.t - max(idn.last_look, idn.first_t))
            valid = cur is not None and cur in cands
            dwell = self.t - self.cue_since
            if not valid or dwell >= (0.9 if any(self.t < self.ids[k.id].recheck_until for k in cands) else 1.6):
                best = max(cands, key=lambda k: need(k) + (0.6 if valid and k is cur else 0.0))
                cur = best
        if cur.id != self.cue_uid:
            self.cue_uid, self.cue_since = cur.id, self.t
        pos, _ = self.world(cur, lead=0.15)
        rel = pos - self.dev[:2]
        self.live.set_cue(math.degrees(math.atan2(rel[0], rel[1])), float(np.hypot(*rel)))

    # -------------------------------------------------------------- scoring (simulation truth only)
    def _truth_of(self, k, targets):
        pos, _ = self.world(k)
        best, bd = None, 0.8
        for tid, kind, p, v in targets:
            d = float(np.hypot(*(p - pos)))
            if d < bd:
                best, bd = (tid, kind), d
        return best

    def _score(self, targets):
        apart = all(float(np.hypot(*(a[2] - b[2]))) > 1.2 for i, a in enumerate(targets) for b in targets[i + 1:])
        for k in self.tracks():
            if k.out_of_view:
                continue
            tr = self._truth_of(k, targets)
            if tr is None:
                continue
            tid, kind = tr
            self.first_track_t.setdefault(kind, self.t)
            lab = self.ids[k.id].label
            res = "checking" if lab == "checking" else "correct" if lab == kind else "wrong"
            self.score[res] += 1
            if apart:
                self.score["apart_" + res] += 1
            if res == "correct":
                self.classify_t.setdefault(kind, self.t - self.first_track_t[kind])
        k = self._trk(self.cue_uid)
        if k is not None:
            tr = self._truth_of(k, targets)
            if tr is not None:
                p = next(t[2] for t in targets if t[0] == tr[0])
                rel_t, rel_c = p - self.dev[:2], self.world(k)[0] - self.dev[:2]
                e = math.degrees(math.atan2(rel_t[0], rel_t[1]) - math.atan2(rel_c[0], rel_c[1]))
                self.cue_err.append(abs((e + 180) % 360 - 180))

    def metrics(self):
        s = self.score
        decided = s["correct"] + s["wrong"]
        total = decided + s["checking"]
        ad = s["apart_correct"] + s["apart_wrong"]
        return {
            "accuracy_pct": 100.0 * s["correct"] / decided if decided else None,
            "accuracy_apart_pct": 100.0 * s["apart_correct"] / ad if ad else None,
            "decided_pct": 100.0 * decided / total if total else None,
            "time_to_id_s": {k: round(v, 1) for k, v in self.classify_t.items()},
            "cue_err_deg": float(np.median(self.cue_err)) if self.cue_err else None,
        }

    # -------------------------------------------------------------- for the viewer
    def tagged_points(self, persist):
        """(n, 5): x y z age tag   tag: -1 room, 0 new but no track, else track uid."""
        r = self.live.recent(persist)
        out = np.zeros((len(r), 5), np.float32)
        if not len(r):
            return out
        out[:, :4] = r[:, [0, 1, 2, 4]]
        out[:, 4] = -1
        if self.bg is not None:
            fg = ~self.bg.is_background(r[:, :3]) & (r[:, 2] < 2.2)
            idx = np.where(fg)[0]
            keep = denoise(r[idx])
            out[idx[~keep], 4] = -2                          # flying pixels: filtered out
            fg[idx[~keep]] = False
            owner = self._assign(r[fg])
            tag = np.where(owner > 0, owner, 0)
            out[np.where(fg)[0], 4] = tag
        return out

    def state(self):
        trks = []
        for k in self.tracker.tracks:
            if k.status != "confirmed":
                continue
            pos, vel = self.world(k)
            idn = self.ids.get(k.id) or Ident(self.t)
            rel = pos - self.dev[:2]
            trks.append({
                "uid": k.id, "label": k.label, "x": round(float(pos[0]), 3), "y": round(float(pos[1]), 3),
                "vx": round(float(vel[0]), 3), "vy": round(float(vel[1]), 3),
                "speed": round(float(np.hypot(*vel)), 2), "range": round(float(np.hypot(*rel)), 2),
                "az": round(math.degrees(math.atan2(rel[0], rel[1])), 1),
                "out_of_view": k.out_of_view, "cls": idn.label, "p_human": round(idn.p_human, 3),
                "height": None if idn.h is None else round(idn.h, 2), "pose": idn.pose, "pts": idn.n,
                "looked_ago": None if idn.last_look < 0 else round(self.t - idn.last_look, 1),
                "trail": [[round(a + self.dev[0], 2), round(b + self.dev[1], 2)] for a, b in list(k.trail)[-25:]],
                "cued": k.id == self.cue_uid, "locked": k.id == self.lock_uid,
            })
        return {
            "t": round(self.t, 2), "tracks": trks,
            "dets": [{"x": round(d.x + self.dev[0], 2), "y": round(d.y + self.dev[1], 2)} for d in self.dets],
            "cue": None if self.live.cue is None else {"az": round(self.live.cue[0], 1), "range": round(self.live.cue[1], 2),
                                                       "uid": self.cue_uid},
            "pan_deg": round(self.live.pan, 2), "sensor_mode": self.sp["mode"],
            "radar": {"name": RADAR.name, "max_range": RADAR.max_range, "fov_deg": RADAR.fov_deg},
            "lidar": {"key": self.sensor_key, "name": self.sp["name"]},
            "actors": self.live.cast.status(), "actions": self.actions,
            "lock_uid": self.lock_uid, "metrics": self.metrics(),
        }
