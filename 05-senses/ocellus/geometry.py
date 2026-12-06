"""OCELLUS 2 samples -> 3D points, in COMB's frame (x right, y forward, z up; device at (0, 0, height)).

The head is a 2D lidar on its side: the beam sweeps a vertical circle (elevation alpha) and the
pan stepper turns that circle (pan psi). Same model as COMB's simulator (_rot2d_dirs)."""
import numpy as np


def to_points(calib, angle16, centroid_q6, pan_deg, peak=None):
    r = calib.range_m(centroid_q6)
    alpha = calib.elevation_rad(angle16)
    psi = np.radians(np.broadcast_to(np.asarray(pan_deg, float), r.shape))
    ok = np.isfinite(r)
    r, alpha, psi = r[ok], alpha[ok], psi[ok]
    c = np.cos(alpha)
    pts = np.stack([r * c * np.sin(psi), r * c * np.cos(psi), calib.height_m + r * np.sin(alpha)], axis=1)
    inten = np.ones(len(pts)) if peak is None else np.clip(np.asarray(peak, float)[ok] / 3000.0, 0, 1)
    return pts, inten


def slice_profile(calib, angle16, centroid_q6):
    """One vertical slice as (signed horizontal distance, height relative to the laser)."""
    r = calib.range_m(centroid_q6)
    a = calib.elevation_rad(angle16)
    return r * np.cos(a), r * np.sin(a)
