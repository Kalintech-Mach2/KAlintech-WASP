"""OCELLUS 2 calibration: turning the dot's pixel position into a range, and the encoder into an angle.

Triangulation:  range = K / (p - p_inf)
    p      dot centre on the TSL1401 (pixels)
    p_inf  where the dot would sit for a target infinitely far away
    K      focal length * baseline / pixel pitch   (16 mm * 80 mm / 63.5 um = 20.16 m*px by design)
Rearranged:  1/range = p/K - p_inf/K,  a straight line in p -> least squares on a few known distances.
"""
import json
import os
from dataclasses import dataclass, asdict

import numpy as np

DEFAULT_PATH = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "ocellus_calib.json")


@dataclass
class Calib:
    K: float = 20.16            # m * px
    p_inf: float = 4.0          # px
    a0_deg: float = 0.0         # encoder reading (deg) when the beam points level, forwards
    spin_dir: int = 1           # +1 if the encoder counts up as the beam swings upwards from level
    height_m: float = 1.05      # laser height above the floor
    min_range: float = 0.12
    max_range: float = 9.0          # the dot is still >2 px from p_inf here; past it, range is meaningless
    fitted: bool = False
    rms_mm: float = None

    def range_m(self, centroid_q6):
        p = np.asarray(centroid_q6, float) / 64.0
        with np.errstate(divide="ignore", invalid="ignore"):
            r = self.K / (p - self.p_inf)
        bad = (np.asarray(centroid_q6) == 0) | ~np.isfinite(r) | (r < self.min_range) | (r > self.max_range)
        return np.where(bad, np.nan, r)

    def elevation_rad(self, angle16):
        a = np.asarray(angle16, float) * (360.0 / 65536.0)
        return np.radians(self.spin_dir * (a - self.a0_deg))

    def save(self, path=DEFAULT_PATH):
        with open(path, "w") as f:
            json.dump(asdict(self), f, indent=1)
        return path

    @classmethod
    def load(cls, path=DEFAULT_PATH):
        if not os.path.exists(path):
            return cls()
        with open(path) as f:
            return cls(**json.load(f))


def fit_range(distances_m, centroids_px):
    """Least squares on 1/z = p/K - p_inf/K, weighted so far points (few px apart) don't dominate."""
    z = np.asarray(distances_m, float)
    p = np.asarray(centroids_px, float)
    if len(z) < 3:
        raise ValueError("need at least 3 distances")
    w = 1.0 / z                              # equalise the error in range terms
    A = np.c_[p, np.ones_like(p)] * w[:, None]
    (a, c), *_ = np.linalg.lstsq(A, (1.0 / z) * w, rcond=None)
    K = 1.0 / a
    p_inf = -c * K
    pred = K / (p - p_inf)
    return K, p_inf, pred - z


def fit_level(d, z, slice_points_min=40):
    """Floor in one vertical slice: lowest straight line of points.
    d = horizontal distance (signed, along the pan direction), z = height relative to the laser.
    Returns (tilt_deg, laser_height_m). The slice is rotated by -tilt to make the floor level."""
    d, z = np.asarray(d, float), np.asarray(z, float)
    ok = np.isfinite(d) & np.isfinite(z) & (np.abs(d) > 0.4) & (z < -0.3)
    d, z = d[ok], z[ok]
    if len(d) < slice_points_min:
        raise ValueError("not enough floor points: is the floor in view?")
    rng = np.random.default_rng(0)
    best, best_in = None, None
    for _ in range(400):                      # RANSAC: the floor is the line with most points under it
        i, j = rng.choice(len(d), 2, replace=False)
        if abs(d[i] - d[j]) < 0.3:
            continue
        m = (z[j] - z[i]) / (d[j] - d[i])
        b = z[i] - m * d[i]
        res = z - (m * d + b)
        inl = np.abs(res) < 0.03
        below = (res < -0.08).sum()           # the floor has nothing under it
        score = inl.sum() - 3 * below
        if best is None or score > best:
            best, best_in = score, inl
    m, b = np.polyfit(d[best_in], z[best_in], 1)
    tilt = np.degrees(np.arctan(m))
    height = -b * np.cos(np.arctan(m))
    return float(tilt), float(height)
