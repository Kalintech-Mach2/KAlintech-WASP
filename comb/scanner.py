"""Simulated lidar scanning with swappable sensor profiles (sensors/*.json), real lidar quirks,
and moving people/animals.

Two kinds of sensor:
  rotating_2d  - a 2D lidar turned on its side, panned by the stepper. Each revolution measures a
                 vertical slice.
  spinning_3d  - a 3D lidar (e.g. Unitree L2) that sprays points over its whole field of view.

Two ways of using it:
  Scanner  - one full map scan (rotating_2d: 240 slices x 180 deg ~ 3 min)
  Live     - keeps scanning forever; recent points fade out. For a 2D lidar the pan either
             sweeps the room, follows a target (aimed by SENTRY in the real system), or stays
             fixed on one slice.

Effects modelled (effects=False turns them off): distance-dependent noise, dark surfaces seen at
shorter range, black glass, grazing angles, glass windows (light passes through), mirrors (phantom
points behind the glass), mixed pixels (points floating at edges), pan motor error, and actors.
"""
import json
import math
import os
import numpy as np

from .scenes import load_scene, ROOT
from .clean import smooth_scanline
from .actors import Cast

SENSOR_DIR = os.path.join(ROOT, "sensors")                                   # bought sensors
SENSOR_DIRS = [SENSOR_DIR, os.path.join(os.path.dirname(ROOT), "ocellus", "sensors")]   # + our own
DEFAULTS = {"mode": "rotating_2d", "rev_hz": 10.0, "samples_per_rev": 450, "range_sigma_mm": 10.0,
            "range_sigma_per_m_mm": 2.0, "min_range": 0.15, "max_range": 12.0, "dark_max_range": 6.0,
            "dropout": 0.01, "beam_divergence_deg": 0.6, "pan_step_deg": 0.75, "pan_range_deg": 180.0,
            "settle_s": 0.55, "revs_per_slice": 2, "pan_error_deg": 0.03, "grazing_cos": 0.12,
            "points_per_s": 64000, "duration_s": 5.0, "fov_v_deg": [-6, 90], "live_points_per_s": 16000}
BLOCK_S = 0.02            # actors are re-posed every 20 ms of sensor time


def list_sensors():
    return sorted(f[:-5] for d in SENSOR_DIRS if os.path.isdir(d) for f in os.listdir(d) if f.endswith(".json"))


def load_sensor(name="stl19p"):
    path = name if name.endswith(".json") else next(
        (os.path.join(d, name + ".json") for d in SENSOR_DIRS if os.path.exists(os.path.join(d, name + ".json"))),
        os.path.join(SENSOR_DIR, name + ".json"))
    with open(path) as f:
        sp = dict(DEFAULTS, **json.load(f))
    sp.setdefault("name", name)
    return sp


def _rot2d_dirs(alpha, psi):
    """Beams of a side-mounted 2D lidar: angle alpha around its own vertical circle, pan psi."""
    h = np.stack([np.sin(psi), np.cos(psi), np.zeros_like(psi)], axis=-1)
    return np.cos(alpha)[:, None] * h + np.sin(alpha)[:, None] * np.array([0, 0, 1.0])


def _3d_dirs(u_az, u_el, fov):
    lo, hi = np.radians(fov)
    az = 2 * math.pi * u_az
    el = np.arcsin(np.sin(lo) + (np.sin(hi) - np.sin(lo)) * u_el)
    return np.stack([np.cos(el) * np.sin(az), np.cos(el) * np.cos(az), np.sin(el)], axis=1)


class Engine:
    """Fires beams into the scene (plus any actors) and returns what the lidar would report."""

    def __init__(self, scene, sp, effects=True, cast=None, software=True):
        self.scene, self.sp, self.effects, self.cast = scene, sp, effects, cast
        self.software = software          # KAlintech firmware/software v2 features (range boost)
        self.counts = {"glass_through": 0, "glass_return": 0, "mirror_phantom": 0, "mixed_pixel": 0, "actor": 0}
        self.attempted = 0
        self.dropped = 0
        self.noise_sq = 0.0
        self.noise_n = 0

    def _info(self, objs, attr, default):
        m = self.scene.mat
        return np.array([m[i][attr] if i >= 0 else default for i in objs])

    def fire(self, d_true, d_bel, times, pose_t, u, g):
        """d_true: where beams really go; d_bel: where the scanner thinks they went.
        times: sensor time of each beam; pose_t: time the actors are posed at for each beam (one value per block).
        u (n, 8) uniforms, g (n,) normals: this beam's own randomness.
        Returns points (m, 3), intensity (m,)."""
        sp, sc, fx = self.sp, self.scene, self.effects
        o = sc.device
        d = d_true
        dist, obj, nrm = sc.raycast(o, d)
        refl = self._info(obj, "refl", 0.0)
        kind = self._info(obj, "kind", "none")
        path = dist.copy()
        cosi = np.abs((d * nrm).sum(axis=1))
        if fx:
            # glass: usually straight through
            g_ = kind == "glass"
            through = g_ & (u[:, 0] >= np.array([sc.mat[i].get("return_prob", 0.08) if i >= 0 else 0 for i in obj]))
            if through.any():
                idx = np.where(through)[0]
                hp = o + d[idx] * dist[idx, None] + d[idx] * 1e-3
                d2, o2, n2 = sc.raycast(hp, d[idx], skip=obj[idx])
                again = self._info(o2, "kind", "none") == "glass"
                if again.any():
                    j = np.where(again)[0]
                    hp2 = hp[j] + d[idx][j] * (d2[j, None] + 1e-3)
                    d3, o3, n3 = sc.raycast(hp2, d[idx][j], skip=o2[j])
                    d2[j] = d2[j] + 1e-3 + d3; o2[j] = o3; n2[j] = n3
                path[idx] = dist[idx] + 1e-3 + d2
                obj[idx] = o2
                refl[idx] = self._info(o2, "refl", 0.0) * 0.85
                cosi[idx] = np.abs((d[idx] * n2).sum(axis=1))
                kind[idx] = "diffuse"
                self.counts["glass_through"] += len(idx)
            self.counts["glass_return"] += int((g_ & ~through).sum())
            # mirror: one bounce, plotted as if straight on
            m_ = kind == "mirror"
            if m_.any():
                idx = np.where(m_)[0]
                n_ = nrm[idx]
                rdir = d[idx] - 2 * (d[idx] * n_).sum(axis=1, keepdims=True) * n_
                hp = o + d[idx] * dist[idx, None] + rdir * 1e-3
                d2, o2, n2 = sc.raycast(hp, rdir, skip=obj[idx])
                path[idx] = dist[idx] + d2
                refl[idx] = self._info(o2, "refl", 0.0) * 0.9
                cosi[idx] = np.abs((rdir * n2).sum(axis=1))
                kind[idx] = "diffuse"
                self.counts["mirror_phantom"] += int(np.isfinite(d2).sum())
        # people / animals: posed at the time of each block of beams
        if self.cast is not None and self.cast.active():
            for b in np.unique(pose_t):
                sel = np.where(pose_t == b)[0]
                self.cast.update(float(b))
                cs = self.cast.scene()
                if cs is None:
                    continue
                da, oa, na = cs.raycast(o, d[sel])
                closer = da < path[sel]
                if closer.any():
                    j = sel[closer]
                    path[j] = da[closer]
                    refl[j] = np.array([cs.mat[i]["refl"] for i in oa[closer]])
                    cosi[j] = np.abs((d[j] * na[closer]).sum(axis=1))
                    kind[j] = "diffuse"
                    self.counts["actor"] += len(j)
        if fx:
            # mixed pixels: the beam has a width; at an edge it averages two distances
            div = math.radians(sp["beam_divergence_deg"]) / 2
            plain = (kind == "diffuse") & np.isfinite(path)
            if div > 0 and plain.any():
                idx = np.where(plain)[0]
                a = 2 * math.pi * u[idx, 1]
                p1 = np.cross(d[idx], np.array([0, 0, 1.0]))
                bad = np.linalg.norm(p1, axis=1) < 1e-6
                p1[bad] = np.array([1.0, 0, 0])
                p1 /= np.linalg.norm(p1, axis=1, keepdims=True)
                p2 = np.cross(d[idx], p1)
                dd = d[idx] + div * (np.cos(a)[:, None] * p1 + np.sin(a)[:, None] * p2)
                dd /= np.linalg.norm(dd, axis=1, keepdims=True)
                d2, _, _ = sc.raycast(o, dd)
                edge = np.isfinite(d2) & (np.abs(d2 - path[idx]) > 0.15) & (u[idx, 2] < 0.35)
                if edge.any():
                    j = idx[edge]
                    w = 0.15 + 0.7 * u[j, 3]
                    path[j] = path[j] + w * (d2[edge] - path[j])
                    self.counts["mixed_pixel"] += int(edge.sum())
        # what actually comes back
        self.attempted += len(d)
        ok = np.isfinite(path) & (path >= sp["min_range"])
        reach = sp["dark_max_range"] + (sp["max_range"] - sp["dark_max_range"]) * np.clip((refl - 0.1) / 0.6, 0, 1)
        nbin = int(sp.get("bin_max", 1)) if self.software else 1
        if nbin > 1:
            # firmware range boost: a dot too faint for one frame is added up over N frames (signal x N,
            # noise x sqrt N), so it reaches sqrt(sqrt N) further but those N beams make only one point
            need = np.ceil(np.maximum(path / reach, 1.0) ** 4)
            far = np.isfinite(path) & (path > reach) & (need <= nbin)
            keep_far = far & (u[:, 4] < 1.0 / need)
            ok &= (path <= reach) | keep_far
            self.counts["binned"] = self.counts.get("binned", 0) + int((keep_far & ok).sum())
        else:
            ok &= path <= reach
        ok &= cosi >= sp["grazing_cos"]
        ok &= u[:, 5] > sp["dropout"]
        ok &= (kind != "black") | (u[:, 1] < 0.25)
        self.dropped += int((~ok).sum())
        if not ok.any():
            return np.zeros((0, 3)), np.zeros(0)
        r_true = path[ok]
        # time-of-flight noise grows ~linearly with range; triangulation grows with range squared
        sigma = (sp["range_sigma_mm"] + sp["range_sigma_per_m_mm"] * r_true
                 + sp.get("range_sigma_per_m2_mm", 0.0) * r_true ** 2) / 1000.0
        sigma = sigma * np.where(refl[ok] < 0.2, 1.6, 1.0)
        noise = sigma * g[ok]
        self.noise_sq += float((noise ** 2).sum())
        self.noise_n += len(noise)
        r = r_true + noise
        pts = o + d_bel[ok] * r[:, None]
        inten = np.clip(refl[ok] * (0.35 + 0.65 * cosi[ok]) / (1 + 0.04 * r), 0, 1)
        return pts, inten

    def noise_mm(self):
        return 1000 * math.sqrt(self.noise_sq / self.noise_n) if self.noise_n else None


def make_cast(scene, actions):
    """actions: {"human": "routine", "dog": "sit", ...} or None for an empty room."""
    if not actions or not getattr(scene, "actors_spec", None):
        return None
    return Cast(scene.actors_spec, actions)


# ---------------------------------------------------------------- one full map scan
class Scanner:
    def __init__(self, scene="house", sensor="stl19p", seed=1, actors=None, effects=True, people=None, software=True):
        """software=True: our v2 software (firmware range boost + scan-line clean-up) where the sensor supports it."""
        self.software = software
        self.scene = load_scene(scene) if isinstance(scene, str) else scene
        self.scene_key = scene if isinstance(scene, str) else self.scene.name
        self.sensor_key = sensor if isinstance(sensor, str) else sensor.get("name", "custom")
        self.sp = load_sensor(sensor) if isinstance(sensor, str) else dict(DEFAULTS, **sensor)
        if people and actors is None:                       # old flag: someone walking through
            actors = {"human": "walk"}
        self.actions = actors
        self.rng = np.random.default_rng(seed)
        self.effects = effects
        sp = self.sp
        if sp["mode"] == "rotating_2d":
            self.slices = int(round(sp["pan_range_deg"] / sp["pan_step_deg"]))
            self.settle = sp["settle_s"]
            self.capture = sp["revs_per_slice"] / sp["rev_hz"]
            self.per_slice = int(sp["revs_per_slice"] * sp["samples_per_rev"])
        else:
            self.slices = int(round(sp["duration_s"] * 10))
            self.settle = 0.0
            self.capture = 0.1
            self.per_slice = int(sp["points_per_s"] * 0.1)
        self.slice_time = self.settle + self.capture
        self.total_time = self.slices * self.slice_time
        self.block = max(1, int(round(BLOCK_S * self.per_slice / self.capture)))
        self.points = np.zeros((self.slices * self.per_slice, 4), np.float32)
        self.reset()

    @property
    def people(self):
        return bool(self.actions)

    def reset(self):
        self.n = 0
        self.t = 0.0
        self.slice = 0
        self.phase_t = 0.0
        self.samples_done = 0
        self.status = "idle"
        self.cast = make_cast(self.scene, self.actions)
        self.engine = Engine(self.scene, self.sp, self.effects, self.cast, self.software)
        self.slice_start = 0

    @property
    def cleanup(self):
        return self.software and bool(self.sp.get("cleanup", False))

    @property
    def counts(self):
        c = dict(self.engine.counts)
        c["person"] = c["actor"]
        return c

    def start(self):
        if self.status in ("idle", "paused"):
            self.status = "scanning"

    def pause(self):
        if self.status == "scanning":
            self.status = "paused"

    @property
    def progress(self):
        return min(1.0, self.t / self.total_time)

    @property
    def pan_deg(self):
        if self.sp["mode"] != "rotating_2d":
            return 0.0
        return min(self.slice, self.slices) * self.sp["pan_step_deg"]

    def advance(self, dt):
        if self.status != "scanning":
            return 0
        before = self.n
        sample_dt = self.capture / self.per_slice
        remaining = dt
        while remaining > 1e-12 and self.slice < self.slices:
            step = min(self.slice_time - self.phase_t, remaining)
            self.phase_t += step
            self.t += step
            remaining -= step
            due = min(self.per_slice, int(max(0.0, self.phase_t - self.settle) / sample_dt + 1e-9))
            if due > self.samples_done:
                if self.samples_done == 0:
                    self._new_slice()
                self._measure(self.samples_done, due)
                self.samples_done = due
            if self.phase_t >= self.slice_time - 1e-12:
                if self.cleanup and self.sp["mode"] == "rotating_2d":
                    seg = self.points[self.slice_start:self.n, :3]
                    self.points[self.slice_start:self.n, :3] = smooth_scanline(seg, self.scene.device, self.sp)
                self.slice_start = self.n
                self.slice += 1
                self.phase_t = 0.0
                self.samples_done = 0
        if self.slice >= self.slices:
            self.status = "done"
        return self.n - before

    def _new_slice(self):
        n = self.per_slice
        self._u = self.rng.random((n, 8))
        self._g = self.rng.normal(0, 1, n)
        self._pan_err = math.radians(self.rng.normal(0, self.sp["pan_error_deg"])) if self.effects else 0.0

    def _measure(self, k0, k1):
        sp = self.sp
        k = np.arange(k0, k1)
        u = self._u[k]
        if sp["mode"] == "rotating_2d":
            spr = sp["samples_per_rev"]
            alpha = 2 * math.pi * (k % spr) / spr + (k // spr) * (math.pi / spr)
            psi = math.radians(self.slice * sp["pan_step_deg"])
            d_bel = _rot2d_dirs(alpha, np.full(len(k), psi))
            d_true = _rot2d_dirs(alpha, np.full(len(k), psi + self._pan_err))
        else:
            d_bel = d_true = _3d_dirs(u[:, 6], u[:, 7], sp["fov_v_deg"])
        times = self.slice * self.slice_time + self.settle + (k + 1) * (self.capture / self.per_slice)
        # pose time = time of the first beam of the block, so it never depends on how advance() was stepped
        base = self.slice * self.per_slice
        k_first = np.maximum((base + k) // self.block * self.block, base) - base
        pose_t = self.slice * self.slice_time + self.settle + (k_first + 1) * (self.capture / self.per_slice)
        pts, inten = self.engine.fire(d_true, d_bel, times, pose_t, u, self._g[k])
        m = len(pts)
        self.points[self.n:self.n + m, :3] = pts
        self.points[self.n:self.n + m, 3] = inten
        self.n += m

    @property
    def dropped(self):
        return self.engine.dropped

    @property
    def attempted(self):
        return self.engine.attempted

    def stats(self):
        sp = self.sp
        return {
            "status": self.status, "progress": self.progress, "slice": self.slice, "slices": self.slices,
            "pan_deg": self.pan_deg, "elapsed_s": self.t, "total_s": self.total_time,
            "eta_s": max(0.0, self.total_time - self.t), "points": int(self.n),
            "dropout_pct": 100 * self.dropped / self.attempted if self.attempted else 0.0,
            "range_noise_mm": self.engine.noise_mm(),
            "sensor": {"key": self.sensor_key, "name": sp["name"], "price": sp.get("price", ""), "mode": sp["mode"]},
            "scene": {"key": self.scene_key, "name": self.scene.name, "triangles": self.scene.n_tris},
            "people": self.people, "effects": self.effects, "artefacts": self.counts,
        }


# ---------------------------------------------------------------- live scanning
LIVE_MODES = {
    "sweep": "lidar sweeps the room ahead (+/-40 deg) back and forth",
    "follow_human": "lidar narrows onto the person (aimed by SENTRY's radar in the real system)",
    "follow_dog": "lidar narrows onto the dog (aimed by SENTRY's radar in the real system)",
    "fixed": "lidar stays still: one vertical slice straight ahead, 10 times a second",
}


class Live:
    """Keeps scanning. Points are stamped with their time so the viewer can fade them out."""

    def __init__(self, scene="house", sensor="stl19p", seed=1, actions=None, mode="sweep", effects=True,
                 keep_s=6.0, software=True):
        self.scene = load_scene(scene) if isinstance(scene, str) else scene
        self.sp = load_sensor(sensor) if isinstance(sensor, str) else dict(DEFAULTS, **sensor)
        self.rng = np.random.default_rng(seed + 1000)
        self.mode = mode
        self.cast = make_cast(self.scene, actions or {})
        self.engine = Engine(self.scene, self.sp, effects, self.cast, software)
        sp = self.sp
        if sp["mode"] == "rotating_2d":
            self.rate = sp["rev_hz"] * sp["samples_per_rev"]
        else:
            self.rate = sp["live_points_per_s"]          # shown thinned out; Python can't keep up with 64k/s
        self.block = max(1, int(round(self.rate * BLOCK_S)))
        self.g_next = 0                                  # global sample counter
        self.t = 0.0
        self.chunks = []                                 # (t_last, array (m, 5): x y z intensity time)
        self.keep_s = keep_s
        self.pan = 0.0                                   # deg, current pan
        self.centre = 0.0
        self.off = 0.0                                   # nod offset from the centre (deg)
        self.cue = None                                  # (az deg, range m) when mode == "cued"
        self.dir = 1.0

    def set_mode(self, mode):
        self.mode = mode

    def set_cue(self, az_deg, rng):
        """mode 'cued': something outside (QUEEN / the radar tracker) says where to look."""
        self.cue = None if az_deg is None else (((az_deg + 90) % 180) - 90, float(rng))

    def _target_az(self):
        if self.mode == "cued":
            return self.cue[0] if self.cue else None
        name = {"follow_human": "human", "follow_dog": "dog"}.get(self.mode)
        if not name or not self.cast:
            return None
        for a in self.cast.actors:
            if a.name == name and a.action != "off":
                dx, dy = a.pos[0] - self.scene.device[0], a.pos[1] - self.scene.device[1]
                az = math.degrees(math.atan2(dx, dy))
                return ((az + 90) % 180) - 90                  # a vertical slice sees both directions
        return None

    def _target_range(self):
        if self.mode == "cued":
            return self.cue[1] if self.cue else 3.0
        name = {"follow_human": "human", "follow_dog": "dog"}.get(self.mode)
        for a in (self.cast.actors if self.cast else []):
            if a.name == name:
                return float(np.hypot(a.pos[0] - self.scene.device[0], a.pos[1] - self.scene.device[1]))
        return 3.0

    def _pan_profile(self, n):
        """Pan angle for each of the next n beams (deg), updated as a stepper would move."""
        dt = 1.0 / self.rate
        out = np.empty(n)
        if self.mode == "fixed":
            out[:] = 0.0
            self.pan = 0.0
            return out
        if self.mode == "sweep" or (self.mode == "cued" and self.cue is None):
            centre, half, speed = 0.0, 40.0, 20.0
            self.centre = 0.0
        else:
            # SENTRY gives bearing + range: centre the nod on the body and size it to ~0.9 m across
            tgt = self._target_az()
            if tgt is not None:
                err = (tgt - self.centre + 90) % 180 - 90
                self.centre += max(-120 * dt * n, min(120 * dt * n, err))
                rng = self._target_range()
                half = min(15.0, max(4.0, math.degrees(math.atan2(0.45, rng))))
            else:
                half = 9.0
            centre, speed = self.centre, 2 * half / 0.8          # one pass across the body every 0.8 s
        # the nod is an offset around the centre, so the beam moves with the target instead of lagging it
        sweeping = self.mode == "sweep" or (self.mode == "cued" and self.cue is None)
        off = max(-half, min(half, self.pan if sweeping else self.off))
        for i in range(n):
            off += self.dir * speed * dt
            if off > half:
                off, self.dir = half, -1.0
            elif off < -half:
                off, self.dir = -half, 1.0
            out[i] = centre + off
        self.off = off
        p = out[-1] if n else self.pan
        self.pan = p
        return out

    def advance(self, dt):
        """Run the live scan forward dt seconds (in fixed-size blocks)."""
        target = self.t + dt
        while True:
            t_next = (self.g_next + self.block) / self.rate
            if t_next > target + 1e-12:
                break
            self._block()
        self.t = target
        cut = self.t - self.keep_s
        self.chunks = [c for c in self.chunks if c[0] >= cut]

    def _block(self):
        sp, n = self.sp, self.block
        g0 = self.g_next
        idx = np.arange(g0, g0 + n)
        times = (idx + 1) / self.rate
        u = self.rng.random((n, 8))
        gn = self.rng.normal(0, 1, n)
        if sp["mode"] == "rotating_2d":
            spr = sp["samples_per_rev"]
            alpha = 2 * math.pi * (idx % spr) / spr + (idx // spr % 2) * (math.pi / spr)
            psi = np.radians(self._pan_profile(n))
            err = math.radians(self.rng.normal(0, sp["pan_error_deg"])) if self.engine.effects else 0.0
            d_bel, d_true = _rot2d_dirs(alpha, psi), _rot2d_dirs(alpha, psi + err)
        else:
            d_bel = d_true = _3d_dirs(u[:, 6], u[:, 7], sp["fov_v_deg"])
        pts, inten = self.engine.fire(d_true, d_bel, times, np.full(n, times[0]), u, gn)
        self.g_next += n
        if len(pts):
            arr = np.zeros((len(pts), 5), np.float32)
            arr[:, :3], arr[:, 3], arr[:, 4] = pts, inten, times[-1]
            self.chunks.append((float(times[-1]), arr))

    def recent(self, persist):
        cut = self.t - persist
        parts = [c[1] for c in self.chunks if c[0] >= cut]
        if not parts:
            return np.zeros((0, 5), np.float32)
        a = np.concatenate(parts)
        a = a[a[:, 4] >= cut]
        a[:, 4] = self.t - a[:, 4]                       # age in seconds
        return a

    def stats(self):
        return {"mode": self.mode, "t": self.t, "pan_deg": self.pan, "rate": self.rate,
                "sensor_mode": self.sp["mode"], "artefacts": dict(self.engine.counts),
                "actors": self.cast.status() if self.cast else []}
