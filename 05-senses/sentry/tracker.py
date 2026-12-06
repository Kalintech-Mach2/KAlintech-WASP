"""Multi-target tracker: gating, data association, track management.

Each scan:
  1. predict every track forward by dt
  2. gate: a detection can only belong to a track if its Mahalanobis distance is
     inside the 99% chi-square gate (2 degrees of freedom -> 9.21)
  3. assign: optimal (Hungarian) assignment over all gated pairs; confirmed tracks are
     preferred over tentative ones
  4. confirmed tracks also gate on radial speed (Doppler): position + speed, 3-dof 99% gate
  5. ambiguity: if two confirmed tracks are close and swapping their detections scores about
     the same, neither is updated - both coast on their own velocity until they separate
  6. duplicates: two confirmed tracks glued together for 1 s are one target -> keep older ID
  5. update matched tracks; a miss only counts if the sensor could actually have seen the
     target - a track that has left the field of view is held "out of view" instead of
     being deleted, so the person keeps their ID when they walk back in
  6. unmatched detections start tentative tracks; 4-of-5 hits to confirm
  7. track quality: a real target is detected ~90% of scans; a "ghost" living off clutter
     far less. Confirmed tracks hit in under half of their last 20 scans are deleted.
"""
from collections import deque
import itertools
import numpy as np
from .kalman import CVKalman
from .assign import assign_with_misses, BIG

GATE_99 = 9.21          # chi-square 99%, 2 dof (position)
GATE_99_3 = 11.34       # chi-square 99%, 3 dof (position + radial speed)
TENTATIVE_PENALTY = 5.0       # makes the assignment prefer feeding confirmed tracks
MISS_COST = GATE_99_3 + TENTATIVE_PENALTY   # price of leaving a track without a detection


class Track:
    _uid = itertools.count(1)

    def __init__(self, det, t, q):
        self.uid = next(Track._uid)          # internal id
        self.id = None                       # public id (T1, T2...) given on confirmation
        self.kf = CVKalman(det.x, det.y, det.R, q=q)
        self.status = "tentative"
        self.hits = deque([True], maxlen=5)
        self.quality = deque([True], maxlen=20)   # longer memory: is this a real target?
        self.misses = 0
        self.out_of_view = False
        self.oov_scans = 0
        self.ambiguous = False
        self.amb_scans = 0
        self.born = t
        self.confirmed_at = None
        self.trail = deque(maxlen=40)
        self.trail.append((det.x, det.y))
        self.last_det = det
        self.last_hit_pos = np.array([det.x, det.y])
        self.last_hit_t = t
        self.threat = None
        self.truth_id = None                 # scoring only
        self.matched_scans = 0
        self.confirmed_scans = 0

    @property
    def label(self):
        return f"T{self.id}" if self.id is not None else f"?{self.uid}"


class Tracker:
    def __init__(self, q=0.8, gate=GATE_99, confirm_hits=4, max_tentative_misses=2,
                 max_confirmed_misses=12, max_pos_sigma=3.0, max_oov_s=15.0,
                 oov_walk=0.5, coverage=None, min_quality=0.5, merge_dist=0.4, merge_scans=10,
                 use_doppler=True, amb_dist=1.0, amb_margin=6.0, max_amb_scans=0,
                 no_birth_radius=0.7, miss_q_boost=1.0, boost_misses=1,
                 stitch_base=1.0, stitch_speed=2.0, stitch_max=2.5, lost_memory_s=3.0):
        """coverage(x, y) -> True if the sensor can see that point well.
        oov_walk: how fast (m/s) an unseen target's possible position spreads out."""
        self.q = q
        self.gate = gate
        self.confirm_hits = confirm_hits
        self.max_tentative_misses = max_tentative_misses
        self.max_confirmed_misses = max_confirmed_misses
        self.max_pos_sigma = max_pos_sigma
        self.max_oov_s = max_oov_s
        self.oov_walk = oov_walk
        self.coverage = coverage or (lambda x, y, edge=False: True)
        self.min_quality = min_quality
        self.merge_dist = merge_dist
        self.merge_scans = merge_scans
        self.use_doppler = use_doppler
        self.stitch_base = stitch_base     # m
        self.stitch_speed = stitch_speed   # m/s: fastest a target could have moved unseen
        self.stitch_max = stitch_max       # m
        self.lost_memory_s = lost_memory_s
        self.amb_dist = amb_dist
        self.amb_margin = amb_margin
        self.max_amb_scans = max_amb_scans
        self.no_birth_radius = no_birth_radius
        self.miss_q_boost = miss_q_boost
        self.boost_misses = boost_misses
        self.tracks: list[Track] = []
        self._next_public = 1
        self._close = {}
        self.lost = []          # recently deleted confirmed tracks: (id, last_hit_pos, last_hit_t)

    def reset(self):
        self.tracks.clear()
        self.lost = []
        self._next_public = 1

    def confirmed(self):
        return [t for t in self.tracks if t.status == "confirmed"]

    def _stitch_candidate(self, new, t):
        """A track this new one is really a continuation of: either held out of view, or a
        confirmed track that has just lost its target (2+ misses in a row, or hit 2 or fewer of its last 5). Births are
        never allowed on top of a healthy confirmed track, so this can't take someone
        else's ID - it only repairs a track that broke."""
        best, best_d = None, None
        for k in self.tracks:
            if k is new or k.status != "confirmed" or getattr(k, "stitched", False):
                continue
            if not (k.out_of_view or k.misses >= 2 or sum(k.hits) <= 2):   # genuinely broken
                continue
            # compare with where it was last actually seen, allowing for how far the target
            # could have moved since then (not with a stale extrapolation that may have overshot)
            dist = float(np.hypot(*(new.kf.x[:2] - k.last_hit_pos)))
            radius = min(self.stitch_base + self.stitch_speed * (t - k.last_hit_t), self.stitch_max)
            if dist <= radius and (best_d is None or dist < best_d):
                best, best_d = k, dist
        for rec in self.lost:                     # deleted moments ago (e.g. broke on a sharp turn)
            dist = float(np.hypot(*(new.kf.x[:2] - rec["pos"])))
            radius = min(self.stitch_base + self.stitch_speed * (t - rec["t"]), self.stitch_max)
            if dist <= radius and (best_d is None or dist < best_d):
                best, best_d = rec, dist
        return best

    def _predict(self, trk, dt):
        if not trk.out_of_view:
            if 0 < trk.misses <= self.boost_misses and self.miss_q_boost > 1:   # may be manoeuvring
                q0 = trk.kf.q
                trk.kf.q = q0 * self.miss_q_boost
                trk.kf.predict(dt)
                trk.kf.q = q0
            else:
                trk.kf.predict(dt)
            return
        # Can't see it: assume it is still somewhere near where it left, uncertainty growing
        # like a slow walk. (Flying it off at its last velocity would put it metres away.)
        kf = trk.kf
        kf.x[2:] = 0.0
        kf.P[:2, 2:] = 0.0
        kf.P[2:, :2] = 0.0
        kf.P[2:, 2:] = np.eye(2) * 1.0
        kf.P[:2, :2] += np.eye(2) * (self.oov_walk ** 2) * dt

    def step(self, dets, t, dt):
        events = []
        for trk in self.tracks:
            self._predict(trk, dt)

        n_t, n_d = len(self.tracks), len(dets)
        cost = np.full((n_t, n_d), BIG)
        for ti, trk in enumerate(self.tracks):
            if trk.out_of_view:
                continue              # held tracks wait for stitching (see confirmation below)
            for di, d in enumerate(dets):
                dp = trk.kf.mahalanobis2((d.x, d.y), d.R)
                if dp >= self.gate:
                    continue
                if trk.status == "confirmed" and self.use_doppler:
                    dt2 = dp + doppler_d2(trk.kf, d)
                    if dt2 < GATE_99_3:
                        cost[ti, di] = dt2
                else:
                    cost[ti, di] = dp

        # --- optimal assignment
        for ti, trk in enumerate(self.tracks):
            if trk.status != "confirmed":
                cost[ti] = np.where(cost[ti] < BIG, cost[ti] + TENTATIVE_PENALTY, BIG)
        matches = dict(assign_with_misses(cost, MISS_COST)) if n_t and n_d else {}

        # --- ambiguity: two confirmed tracks so close that swapping their detections costs
        # about the same. Don't guess - let both coast on their own velocity until they part.
        ambiguous, held_d = set(), set()
        idx = [ti for ti, k in enumerate(self.tracks) if k.status == "confirmed" and not k.out_of_view]
        for i, a in enumerate(idx):
            for b in idx[i + 1:]:
                ka, kb = self.tracks[a], self.tracks[b]
                if np.hypot(*(ka.kf.x[:2] - kb.kf.x[:2])) > self.amb_dist:
                    continue
                if max(ka.amb_scans, kb.amb_scans) >= self.max_amb_scans:
                    continue                    # coasted long enough: decide on the data
                da, db = matches.get(a), matches.get(b)
                if da is not None and db is not None:
                    sep = np.hypot(dets[da].x - dets[db].x, dets[da].y - dets[db].y)
                    cur, alt = cost[a, da] + cost[b, db], cost[a, db] + cost[b, da]
                    if sep < self.amb_dist and alt < BIG and alt - cur < self.amb_margin:
                        ambiguous |= {a, b}
                        held_d |= {da, db}
                else:
                    d = da if da is not None else db
                    other = b if da is not None else a
                    if d is not None and cost[other, d] < BIG:    # one blob that fits both
                        ambiguous |= {a, b}
                        held_d.add(d)
        for ti in ambiguous:
            matches.pop(ti, None)

        used_d = set(matches.values()) | held_d

        # --- update / miss
        for ti, trk in enumerate(self.tracks):
            if ti in ambiguous:                # coasting through a crossing: not a miss
                trk.last_det = None
                trk.ambiguous = True
                trk.amb_scans += 1
                trk.trail.append((float(trk.kf.x[0]), float(trk.kf.x[1])))
                continue
            trk.ambiguous = False
            trk.amb_scans = 0
            if ti in matches:
                d = dets[matches[ti]]
                trk.out_of_view = False
                trk.oov_scans = 0
                trk.kf.update((d.x, d.y), d.R)
                trk.last_hit_pos = trk.kf.x[:2].copy()
                trk.last_hit_t = t
                trk.hits.append(True)
                trk.quality.append(True)
                trk.misses = 0
                trk.last_det = d
            else:
                trk.last_det = None
                trk.hits.append(False)
                x, y = trk.kf.x[:2]
                healthy = sum(trk.quality) / len(trk.quality) >= 0.7
                if trk.status == "confirmed" and (trk.out_of_view or (healthy and not self.coverage(x, y))):
                    if not trk.out_of_view:
                        events.append(("info", f"{trk.label} left the field of view, holding ID"))
                    trk.out_of_view = True
                    trk.oov_scans += 1
                else:
                    trk.misses += 1
                    trk.quality.append(False)
            trk.trail.append((float(trk.kf.x[0]), float(trk.kf.x[1])))
            if trk.status == "tentative" and sum(trk.hits) >= self.confirm_hits:
                trk.status = "confirmed"
                trk.confirmed_at = t
                held = self._stitch_candidate(trk, t)
                if held is not None:            # same target: give the old ID back
                    if isinstance(held, dict):
                        trk.id = held["id"]
                        self.lost.remove(held)
                        what = "track repaired"
                    else:
                        trk.id = held.id
                        held.stitched = True
                        what = "back in view" if held.out_of_view else "track repaired"
                    events.append(("info", f"{trk.label} {what} (ID kept)"))
                else:
                    trk.id = self._next_public
                    self._next_public += 1
                    events.append(("info", f"{trk.label} confirmed at {np.hypot(*trk.kf.x[:2]):.1f} m"))

        # --- delete
        keep = []
        for trk in self.tracks:
            if getattr(trk, "stitched", False):
                continue
            if trk.out_of_view:
                if trk.oov_scans * dt > self.max_oov_s:
                    events.append(("warn", f"{trk.label} dropped: out of view for {self.max_oov_s:.0f} s"))
                    continue
                keep.append(trk)
                continue
            sig = float(np.sqrt(max(trk.kf.P[0, 0], trk.kf.P[1, 1])))
            limit = self.max_confirmed_misses if trk.status == "confirmed" else self.max_tentative_misses
            if trk.misses > limit or sig > self.max_pos_sigma:
                if trk.status == "confirmed":
                    events.append(("warn", f"{trk.label} lost (no detection for {trk.misses} scans)"))
                continue
            if trk.status == "confirmed" and len(trk.quality) == trk.quality.maxlen \
                    and sum(trk.quality) / len(trk.quality) < self.min_quality:
                events.append(("warn", f"{trk.label} dropped: weak track (likely clutter)"))
                continue
            keep.append(trk)
        for trk in self.tracks:
            if trk not in keep and trk.status == "confirmed" \
                    and not getattr(trk, "stitched", False):
                self.lost.append({"id": trk.id, "pos": trk.last_hit_pos.copy(), "t": trk.last_hit_t})
        self.tracks = keep
        for r in self.lost:
            r.setdefault("died", t)
        # forget a lost track a few seconds after it was deleted
        self.lost = [r for r in self.lost if t - r["died"] <= self.lost_memory_s]

        # --- duplicates: two confirmed tracks glued to one target -> keep the older ID
        conf = [k for k in self.tracks if k.status == "confirmed" and not k.out_of_view]
        drop = set()
        for i, a in enumerate(conf):
            for b in conf[i + 1:]:
                close = np.hypot(*(a.kf.x[:2] - b.kf.x[:2])) < self.merge_dist and \
                    np.hypot(*(a.kf.x[2:] - b.kf.x[2:])) < 0.5
                key = (min(a.uid, b.uid), max(a.uid, b.uid))
                self._close[key] = self._close.get(key, 0) + 1 if close else 0
                if self._close[key] >= self.merge_scans:
                    young = a if a.id > b.id else b
                    old = b if young is a else a
                    drop.add(young.uid)
                    events.append(("info", f"{young.label} merged into {old.label} (duplicate)"))
        if drop:
            self.tracks = [k for k in self.tracks if k.uid not in drop]

        # --- births: but not right on top of a confirmed track (that's the same target)
        for di, d in enumerate(dets):
            if di in used_d:
                continue
            if any(trk.status == "confirmed" and not trk.out_of_view and
                   (d2_ok(trk, d) or np.hypot(d.x - trk.kf.x[0], d.y - trk.kf.x[1]) < self.no_birth_radius)
                   for trk in self.tracks):
                continue
            self.tracks.append(Track(d, t, self.q))
        return events


def doppler_d2(kf, d):
    """How far the measured radial speed is from what this track predicts, in sigmas^2.
    A walking person has a definite approach/recede speed; clutter is ~0. This is what lets
    the tracker refuse a false return that happens to land in the right place."""
    x, y, vx, vy = kf.x
    r = max(float(np.hypot(x, y)), 1e-6)
    vr = (x * vx + y * vy) / r
    J = np.array([(vx * r * r - (x * vx + y * vy) * x) / r ** 3,
                  (vy * r * r - (x * vx + y * vy) * y) / r ** 3,
                  x / r, y / r])
    var = float(J @ kf.P @ J) + d.vr_var
    return (d.vr - vr) ** 2 / max(var, 1e-9)


def d2_ok(trk, d):
    return trk.kf.mahalanobis2((d.x, d.y), d.R) < GATE_99
