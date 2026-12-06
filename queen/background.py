"""Background model: the finished COMB map as a voxel grid.

Live lidar points that land in (or right next to) an occupied map voxel are the room.
Anything else is new: a person, a dog, a moved chair. This is plain change detection,
the same trick security lidars use.
"""
import numpy as np


class Background:
    def __init__(self, map_pts, vox=0.08, dilate=1, floor_z=0.06):
        p = np.asarray(map_pts, float)[:, :3]
        p = p[np.isfinite(p).all(axis=1)]
        self.vox = vox
        self.floor_z = floor_z
        self.lo = p.min(axis=0) - (dilate + 1) * vox
        hi = p.max(axis=0) + (dilate + 1) * vox
        self.shape = tuple(np.ceil((hi - self.lo) / vox).astype(int) + 1)
        g = np.zeros(self.shape, bool)
        i = np.floor((p - self.lo) / vox).astype(int)
        g[i[:, 0], i[:, 1], i[:, 2]] = True
        for _ in range(dilate):                       # grow by one voxel in every direction
            h = g.copy()
            for ax in range(3):
                sl_a = [slice(None)] * 3
                sl_b = [slice(None)] * 3
                sl_a[ax], sl_b[ax] = slice(1, None), slice(None, -1)
                h[tuple(sl_a)] |= g[tuple(sl_b)]
                h[tuple(sl_b)] |= g[tuple(sl_a)]
            g = h
        self.grid = g
        self.n_map = len(p)

    def is_background(self, pts):
        """True for points that belong to the mapped room (or are outside it / on the floor)."""
        p = np.asarray(pts, float)[:, :3]
        out = np.ones(len(p), bool)
        if not len(p):
            return out
        i = np.floor((p - self.lo) / self.vox).astype(int)
        inside = ((i >= 0) & (i < np.array(self.shape))).all(axis=1)
        j = i[inside]
        out[inside] = self.grid[j[:, 0], j[:, 1], j[:, 2]]
        out |= p[:, 2] < self.floor_z                 # floor: never a target
        return out

    def occupancy(self):
        return float(self.grid.mean())
