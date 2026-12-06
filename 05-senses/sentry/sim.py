"""Simulated world: moving targets and a radar-like sensor.

Frame: sensor at the origin, +y straight ahead (boresight), +x to the right. Metres.
Azimuth = atan2(x, y): 0 straight ahead, positive to the right.

The sensor only sees what a real one would: noisy range/bearing/radial-speed reports,
missed detections, false alarms (clutter) and, like the LD2450, a cap on reports per scan.
Truth fields on a Detection exist only so we can score the tracker. The tracker never reads them.
"""
from dataclasses import dataclass, field
import math
import numpy as np


# ---------------------------------------------------------------- targets
PEOPLE = ("person", "runner", "intruder")

@dataclass
class Target:
    tid: int
    kind: str                       # "person", "runner", "drone"... (truth only)
    pos: np.ndarray
    vel: np.ndarray = field(default_factory=lambda: np.zeros(2))
    mode: str = "waypoints"         # "waypoints" | "wander"
    waypoints: list = field(default_factory=list)
    loop: bool = True
    speed: float = 1.0
    accel: float = 1.5              # m/s^2 limit when turning/speeding up (walking person)
    box: tuple = (-2.5, 2.5, 1.0, 5.0)   # wander area: xmin, xmax, ymin, ymax
    wp_index: int = 0
    alive: bool = True
    heading: float | None = None
    cruise: float = 0.0

    def step(self, dt, rng, others=()):
        if not self.alive:
            return
        if self.mode == "waypoints":
            if not self.waypoints:
                v_des = np.zeros(2)
            else:
                goal = np.asarray(self.waypoints[self.wp_index], float)
                d = goal - self.pos
                dist = float(np.hypot(*d))
                if dist < 0.15:
                    self.wp_index += 1
                    if self.wp_index >= len(self.waypoints):
                        if self.loop:
                            self.wp_index = 0
                        else:
                            self.alive = False
                            return
                    goal = np.asarray(self.waypoints[self.wp_index], float)
                    d = goal - self.pos
                    dist = float(np.hypot(*d))
                v_des = d / max(dist, 1e-9) * self.speed
        else:
            # wander like a person: heading drifts smoothly, speed eases between strolling and
            # pausing, steer back towards the room when near a wall, step around other people
            if self.heading is None:
                self.heading = float(rng.uniform(-math.pi, math.pi))
                self.cruise = self.speed * 0.7
            self.heading += rng.normal(0, 0.9) * math.sqrt(dt)
            self.cruise += (self.speed * 0.7 - self.cruise) * dt / 4 + rng.normal(0, 0.35) * math.sqrt(dt)
            self.cruise = min(max(self.cruise, 0.0), self.speed)
            xmin, xmax, ymin, ymax = self.box
            margin = 0.6
            steer = np.zeros(2)
            if self.pos[0] < xmin + margin: steer[0] += 1
            if self.pos[0] > xmax - margin: steer[0] -= 1
            if self.pos[1] < ymin + margin: steer[1] += 1
            if self.pos[1] > ymax - margin: steer[1] -= 1
            for o in others:                       # personal space ~1 m
                if o is self or not o.alive:
                    continue
                d = self.pos - o.pos
                dist = float(np.hypot(*d))
                if 1e-6 < dist < 1.0:
                    steer += d / dist * (1.0 - dist) * 3.0
            if steer.any():                        # turn smoothly (max ~1.5 rad/s) towards steer
                want = math.atan2(steer[1], steer[0])
                err = (want - self.heading + math.pi) % (2 * math.pi) - math.pi
                self.heading += max(-1.5 * dt, min(1.5 * dt, err))
            v_des = self.cruise * np.array([math.cos(self.heading), math.sin(self.heading)])
        dv = v_des - self.vel
        n = float(np.hypot(*dv))
        lim = self.accel * dt
        if n > lim:
            dv *= lim / n
        self.vel = self.vel + dv
        self.pos = self.pos + self.vel * dt
        if self.mode == "wander":                  # bodies can't overlap: keep >= 0.6 m apart
            for o in others:
                if o is self or not o.alive or o.kind not in PEOPLE:
                    continue
                d = self.pos - o.pos
                dist = float(np.hypot(*d))
                if 1e-6 < dist < 0.6:
                    self.pos = self.pos + d / dist * (0.6 - dist)
                    away = float(self.vel @ (d / dist))
                    if away < 0:                   # stop walking into them
                        self.vel = self.vel - away * d / dist


# ---------------------------------------------------------------- sensor
@dataclass
class SensorConfig:
    name: str = "LD2450-like"
    max_range: float = 6.0          # m
    min_range: float = 0.3
    fov_deg: float = 120.0          # total field of view
    range_sigma: float = 0.08       # m
    az_sigma_deg: float = 1.5
    vr_sigma: float = 0.10          # m/s
    pd: float = 0.92                # probability of detection
    clutter_per_scan: float = 0.3   # mean false alarms per scan
    max_reports: int | None = 3     # LD2450 reports at most 3 targets
    rate_hz: float = 10.0


@dataclass
class Detection:
    x: float
    y: float
    r: float
    az: float                       # rad
    vr: float                       # radial speed, + = moving away
    R: np.ndarray                   # 2x2 covariance in x,y
    vr_var: float = 0.01            # radial-speed variance
    truth_id: int | None = None     # None = clutter (truth, for scoring only)


def polar_cov(r, az, sr, saz):
    """Range/bearing noise -> x/y covariance (first-order)."""
    J = np.array([[math.sin(az), r * math.cos(az)],
                  [math.cos(az), -r * math.sin(az)]])
    return J @ np.diag([sr ** 2, saz ** 2]) @ J.T + np.eye(2) * 1e-6


class SimSensor:
    def __init__(self, cfg: SensorConfig, rng):
        self.cfg = cfg
        self.rng = rng
        self.noise_scale = 1.0

    def in_view(self, x, y):
        r = math.hypot(x, y)
        az = math.atan2(x, y)
        return self.cfg.min_range <= r <= self.cfg.max_range and abs(math.degrees(az)) <= self.cfg.fov_deg / 2

    def covers(self, x, y, margin_deg=8.0, margin_r=0.3, edge=False):
        """True if (x, y) is well inside the field of view - used by the tracker to tell
        'missed it' from 'couldn't have seen it'. edge=True uses a wider margin: the band
        where someone walking back into view would first appear."""
        if edge:
            margin_deg, margin_r = margin_deg * 2.5, margin_r * 2.5
        r = math.hypot(x, y)
        az = abs(math.degrees(math.atan2(x, y)))
        c = self.cfg
        return c.min_range + margin_r <= r <= c.max_range - margin_r and az <= c.fov_deg / 2 - margin_deg

    def scan(self, targets):
        c, rng, k = self.cfg, self.rng, self.noise_scale
        sr, saz, svr = c.range_sigma * k, math.radians(c.az_sigma_deg) * k, c.vr_sigma * k
        dets = []
        for t in targets:
            if not t.alive or not self.in_view(*t.pos):
                continue
            if rng.random() > c.pd:
                continue
            r_true = float(np.hypot(*t.pos))
            az_true = math.atan2(t.pos[0], t.pos[1])
            vr_true = float(t.pos @ t.vel) / max(r_true, 1e-9)
            r = r_true + rng.normal(0, sr)
            az = az_true + rng.normal(0, saz)
            dets.append(self._make(r, az, vr_true + rng.normal(0, svr), sr, saz, svr, t.tid))
        for _ in range(rng.poisson(c.clutter_per_scan * k)):
            r = rng.uniform(c.min_range, c.max_range)
            az = math.radians(rng.uniform(-c.fov_deg / 2, c.fov_deg / 2))
            dets.append(self._make(r, az, rng.normal(0, 0.3), sr, saz, svr, None))
        if c.max_reports is not None and len(dets) > c.max_reports:
            dets.sort(key=lambda d: d.r)      # closest = strongest return
            dets = dets[:c.max_reports]
        return dets

    @staticmethod
    def _make(r, az, vr, sr, saz, svr, truth_id):
        return Detection(x=r * math.sin(az), y=r * math.cos(az), r=r, az=az, vr=vr,
                         R=polar_cov(r, az, sr, saz), vr_var=svr ** 2, truth_id=truth_id)


# ---------------------------------------------------------------- scenarios
def _circle(cx, cy, rad, n=16):
    return [(cx + rad * math.cos(2 * math.pi * i / n), cy + rad * math.sin(2 * math.pi * i / n)) for i in range(n)]


SCENARIOS = {
    "room": "Two people wandering around a room (LD2450-like sensor, 6 m).",
    "intruder": "Someone wanders at the back, then a second person walks straight at the sensor.",
    "crossing": "Two people repeatedly cross paths, passing 0.6 m apart. Tests whether IDs swap.",
    "busy": "Long-range sensor, five targets incl. a fast circling drone, plus heavy clutter.",
}


def build_scenario(name):
    """Returns (SensorConfig, list of (spawn_time_s, Target), protected_zone_radius_m)."""
    T = lambda tid, kind, pos, **kw: Target(tid=tid, kind=kind, pos=np.array(pos, float), **kw)
    if name == "room":
        return SensorConfig(), [
            (0.0, T(1, "person", (-1.5, 3.5), mode="wander", speed=1.0)),
            (0.0, T(2, "person", (1.5, 2.5), mode="wander", speed=0.8)),
        ], 1.2
    if name == "intruder":
        return SensorConfig(), [
            (0.0, T(1, "person", (0.0, 5.0), mode="wander", speed=0.7, box=(-2.0, 2.0, 4.0, 5.5))),
            (3.0, T(2, "person", (2.6, 5.3), waypoints=[(0.8, 2.5), (0.05, 0.4)], loop=False, speed=1.4)),
        ], 1.2
    if name == "crossing":
        return SensorConfig(max_reports=None), [
            # paths cross, but the people pass 0.6 m apart (shoulder to shoulder) - real people
            # don't walk through each other, and an LD2450 can't split two closer than that
            (0.0, T(1, "person", (-2.5, 3.6), waypoints=[(2.5, 2.4), (-2.5, 3.6)], speed=1.1)),
            (0.0, T(2, "person", (2.5, 4.2), waypoints=[(-2.5, 3.0), (2.5, 4.2)], speed=1.1)),
        ], 1.2
    if name == "busy":
        cfg = SensorConfig(name="long-range", max_range=20.0, fov_deg=140.0, range_sigma=0.25,
                           az_sigma_deg=1.0, pd=0.9, clutter_per_scan=1.5, max_reports=None)
        return cfg, [
            (0.0, T(1, "person", (-6, 12), mode="wander", speed=1.3, box=(-10, 10, 6, 18))),
            (0.0, T(2, "person", (5, 9), mode="wander", speed=1.0, box=(-10, 10, 6, 18))),
            (0.0, T(3, "drone", (8, 14), waypoints=_circle(4, 14, 4), speed=5.0, accel=8.0)),
            (2.0, T(4, "vehicle", (-14, 15), waypoints=[(14, 10), (-14, 15)], speed=3.5)),
            (6.0, T(5, "runner", (9, 17), waypoints=[(1, 6), (0, 0.8)], loop=False, speed=3.0)),
        ], 4.0
    raise KeyError(name)


def make_intruder(tid, cfg, rng, zone):
    """A target that comes in from the edge of view and heads for the sensor."""
    half = math.radians(cfg.fov_deg / 2) * 0.85
    az = rng.uniform(-half, half)
    r0 = cfg.max_range * 0.95
    start = (r0 * math.sin(az), r0 * math.cos(az))
    aim = rng.uniform(-0.4, 0.4) * zone
    speed = rng.uniform(0.25, 0.5) * cfg.max_range / 3.0
    return Target(tid=tid, kind="intruder", pos=np.array(start), waypoints=[(aim, zone * 0.3)],
                  loop=False, speed=speed, accel=4.0)
