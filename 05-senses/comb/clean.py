"""Scan-line clean-up: software that makes a noisy lidar look like a better one.

A rotating 2D lidar measures one vertical slice at a time, point after point round a circle.
Neighbouring points on a wall/floor/ceiling lie on a straight line in that slice, and the noise is
almost all ALONG THE BEAM (range noise). So for each point:
  1. take its neighbours along the scan line that are close enough to be the same surface
  2. fit a straight line through them (total least squares)
  3. if they really are a straight surface (small spread), slide the point along its own beam onto
     that line.  Averaging ~7 points cuts the noise by ~2.5x.
Edges are kept: neighbours across a jump (a chair in front of a wall) are left out, corners fail the
straightness test and are left alone. It can't invent detail that was never measured.
"""
import numpy as np


def sigma_m(sp, r):
    return (sp["range_sigma_mm"] + sp["range_sigma_per_m_mm"] * r + sp.get("range_sigma_per_m2_mm", 0.0) * r ** 2) / 1000.0


def smooth_scanline(pts, origin, sp, k=3, max_move_sigmas=3.0):
    """pts: (n, 3) points of ONE slice in scan order. Returns a cleaned copy."""
    p = np.asarray(pts, float)
    n = len(p)
    if n < 2 * k + 1:
        return p.copy()
    o = np.asarray(origin, float)
    rel = p - o
    r = np.linalg.norm(rel, axis=1)
    d = rel / np.maximum(r, 1e-9)[:, None]
    sig = sigma_m(sp, r)
    offs = np.arange(-k, k + 1)
    idx = np.clip(np.arange(n)[:, None] + offs[None, :], 0, n - 1)          # (n, W)
    nb = p[idx]                                                               # (n, W, 3)
    gap = np.linalg.norm(nb - p[:, None, :], axis=2)
    w = (gap < (4 * sig + 0.03)[:, None]).astype(float)                       # same surface only
    w[(idx == np.arange(n)[:, None]) & (offs[None, :] != 0)] = 0.0            # clipped duplicates at the ends
    cnt = w.sum(1)
    c = (nb * w[:, :, None]).sum(1) / cnt[:, None]
    x = (nb - c[:, None, :]) * np.sqrt(w)[:, :, None]
    cov = np.einsum("nwi,nwj->nij", x, x) / cnt[:, None, None]
    ev, evec = np.linalg.eigh(cov)                                            # ascending
    v = evec[:, :, 2]                                                         # line direction
    spread = np.sqrt(np.maximum(ev[:, 1], 0))                                 # thickness across the line
    # closest point between the beam (o + t d) and the fitted line (c + s v)
    b = (d * v).sum(1)
    w0 = o - c
    denom = 1 - b ** 2
    t = (b * (v * w0).sum(1) - (d * w0).sum(1)) / np.where(denom > 1e-9, denom, 1.0)
    ok = (cnt >= 5) & (denom > 0.1) & (spread < 2.0 * sig + 0.005) & (np.abs(t - r) < max_move_sigmas * sig)
    out = p.copy()
    out[ok] = o + d[ok] * t[ok, None]
    return out
