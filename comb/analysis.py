"""Turning a raw point cloud into useful facts, plus export.

measure_room: finds the floor, ceiling and the four walls nearest the device from the points
alone (it knows nothing about the house), and reports the room's size. If a surface isn't
visible enough to be sure, it says so (None) instead of guessing.
"""
import numpy as np


def _refine(v, centre):
    """Centre of a noisy cluster: median of nearby points, twice, narrowing in."""
    for half in (0.10, 0.05):
        near = v[np.abs(v - centre) < half]
        if len(near) == 0:
            return centre
        centre = float(np.median(near))
    return centre


def _surface(values, lo, hi, pick, bin_m=0.02, min_frac=0.15, min_count=50):
    """A dense flat surface along one axis between lo and hi.
    pick: 'nearest_low' = strong bin with the largest value (closest from below),
          'nearest_high' = strong bin with the smallest value, 'lowest', 'highest', 'max'."""
    v = values[(values >= lo) & (values <= hi)]
    if len(v) < min_count:
        return None
    hist, edges = np.histogram(v, np.arange(lo, hi + bin_m, bin_m))
    if hist.max() < 2 * min_count / 5 and bin_m < 0.05:
        # sparse or noisy (far wall, triangulation lidar): look again with coarser bins
        hist, edges = np.histogram(v, np.arange(lo, hi + 5 * bin_m, 5 * bin_m))
    if hist.max() < min_count / 5:
        return None
    strong = np.where(hist >= max(min_frac * hist.max(), 4))[0]   # a few stray points are not a wall
    i = {"nearest_low": strong.max(), "nearest_high": strong.min(), "lowest": strong.min(),
         "highest": strong.max(), "max": hist.argmax()}[pick]
    return _refine(v, 0.5 * (edges[i] + edges[i + 1]))


def _layer(p, lo, hi, pick, min_spread=2.0):
    """Floor or ceiling: a horizontal layer that is wide in both directions (so a sofa seat
    or a table top can't be mistaken for the floor)."""
    z = p[:, 2]
    v = z[(z >= lo) & (z <= hi)]
    if len(v) < 200:
        return None
    hist, edges = np.histogram(v, np.arange(lo, hi + 0.02, 0.02))
    order = np.argsort(edges[:-1]) if pick == "lowest" else np.argsort(-edges[:-1])
    for i in order:
        if hist[i] < 0.05 * hist.max():
            continue
        # a real floor/ceiling is a sharp spike in density; a wall is flat across heights
        around = np.concatenate([hist[max(0, i - 12):max(0, i - 2)], hist[i + 3:i + 13]])
        if len(around) and hist[i] < 3 * max(np.median(around), 1):
            continue
        c = 0.5 * (edges[i] + edges[i + 1])
        sel = p[np.abs(z - c) < 0.03]
        if len(sel) < 200:
            continue
        sx, sy = np.percentile(sel[:, 0], 95) - np.percentile(sel[:, 0], 5), \
            np.percentile(sel[:, 1], 95) - np.percentile(sel[:, 1], 5)
        if sx >= min_spread and sy >= min_spread:
            return _refine(z[(z >= lo) & (z <= hi)], c)
    return None


def measure_room(points, device=(0.0, 0.0, 1.05)):
    p = np.asarray(points)[:, :3]
    if len(p) < 1000:
        return None
    dz = device[2]
    floor = _layer(p, dz - 3.0, dz - 0.3, "lowest")
    ceiling = _layer(p, dz + 0.3, dz + 4.0, "highest")
    if floor is None or ceiling is None:
        # noisy long-range sensor (e.g. a triangulation lidar): far floor points smear the layer out,
        # so try again with what's within 2.5 m, where the range noise is small
        near = p[np.hypot(p[:, 0] - device[0], p[:, 1] - device[1]) < 2.5]
        floor = floor if floor is not None else _layer(near, dz - 3.0, dz - 0.3, "lowest", min_spread=1.2)
        ceiling = ceiling if ceiling is not None else _layer(near, dz + 0.3, dz + 4.0, "highest", min_spread=1.2)
    out = {"floor_z": floor, "ceiling_z": ceiling,
           "height": ceiling - floor if floor is not None and ceiling is not None else None}
    if ceiling is None:
        return out
    # walls: a thin band just under the ceiling, where furniture almost never reaches
    band = p[(p[:, 2] > ceiling - 0.30) & (p[:, 2] < ceiling - 0.10)]
    dx, dy = device[0], device[1]
    # front/back from a narrow strip straight ahead/behind (keeps the side walls out of it)
    strip = band[np.abs(band[:, 0] - dx) < 0.5]
    back = _surface(strip[:, 1], dy - 12, dy - 0.1, "nearest_low", min_count=20)
    front = _surface(strip[:, 1], dy + 0.2, dy + 12, "nearest_high", min_count=20)
    # side walls: only between the front and back walls
    y0 = (back + 0.3) if back is not None else dy - 1
    y1 = (front - 0.3) if front is not None else dy + 6
    side = band[(band[:, 1] > y0) & (band[:, 1] < y1)]
    left = _surface(side[:, 0], dx - 12, dx - 0.2, "nearest_low")
    right = _surface(side[:, 0], dx + 0.2, dx + 12, "nearest_high")
    if None not in (left, right):
        out.update(left_x=left, right_x=right, width=right - left)
    if None not in (back, front):
        out.update(back_y=back, front_y=front, length=front - back)
    return out


def voxel_downsample(points, voxel=0.05):
    p = np.asarray(points)
    keys = np.floor(p[:, :3] / voxel).astype(np.int64)
    _, first = np.unique(keys, axis=0, return_index=True)
    return p[np.sort(first)]


def ply_bytes(points):
    """Binary PLY (x y z intensity) - opens in MeshLab, CloudCompare, Blender, and MATLAB pcread."""
    p = np.ascontiguousarray(np.asarray(points, dtype="<f4")[:, :4])
    header = ("ply\nformat binary_little_endian 1.0\n"
              f"comment KAlintech COMB simulated scan\nelement vertex {len(p)}\n"
              "property float x\nproperty float y\nproperty float z\nproperty float intensity\n"
              "end_header\n").encode()
    return header + p.tobytes()
