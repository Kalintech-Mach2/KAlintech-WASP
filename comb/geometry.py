"""Triangle-mesh scene and fast ray casting.

Everything in a scene is triangles, grouped into objects. Each object has a material and an
axis-aligned bounding box. A ray is first tested against every object's box (cheap), and only
objects whose box it enters get the exact ray-triangle test (Moller-Trumbore). That makes
round shapes, rotated furniture and imported Fusion 360 models (.obj) all work the same way.
"""
from dataclasses import dataclass
import math
import numpy as np

from .materials import MATERIALS

EPS = 1e-9


@dataclass
class Obj:
    name: str
    tris: np.ndarray          # (T, 3, 3)
    material: str = "white_paint"


# ---------------------------------------------------------------- primitives
def box_tris(lo, hi):
    x0, y0, z0 = lo
    x1, y1, z1 = hi
    v = np.array([[x0, y0, z0], [x1, y0, z0], [x1, y1, z0], [x0, y1, z0],
                  [x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1]], float)
    f = [(0, 2, 1), (0, 3, 2), (4, 5, 6), (4, 6, 7), (0, 1, 5), (0, 5, 4),
         (2, 3, 7), (2, 7, 6), (1, 2, 6), (1, 6, 5), (3, 0, 4), (3, 4, 7)]
    return v[np.array(f)]


def cylinder_tris(cx, cy, z0, z1, r, n=20):
    a = np.linspace(0, 2 * math.pi, n, endpoint=False)
    ring = np.stack([cx + r * np.cos(a), cy + r * np.sin(a)], axis=1)
    tris = []
    for i in range(n):
        p, q = ring[i], ring[(i + 1) % n]
        tris += [[(*p, z0), (*q, z0), (*q, z1)], [(*p, z0), (*q, z1), (*p, z1)],
                 [(cx, cy, z0), (*q, z0), (*p, z0)], [(cx, cy, z1), (*p, z1), (*q, z1)]]
    return np.array(tris, float)


def transform(tris, at=(0, 0, 0), rot_deg=0.0, scale=1.0):
    """Rotate about z (degrees), scale, then move to `at`."""
    c, s = math.cos(math.radians(rot_deg)), math.sin(math.radians(rot_deg))
    R = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    return (tris * scale) @ R.T + np.asarray(at, float)


def load_obj(path, units_to_m=0.001, z_up=True):
    """Minimal Wavefront .obj reader (vertices + faces, polygons fan-triangulated).
    Fusion 360 exports in mm by default -> units_to_m = 0.001. If the model was exported
    Y-up, pass z_up=False and it is turned so Z is up."""
    verts, tris = [], []
    with open(path) as f:
        for line in f:
            parts = line.split()
            if not parts:
                continue
            if parts[0] == "v":
                verts.append([float(x) for x in parts[1:4]])
            elif parts[0] == "f":
                idx = [int(p.split("/")[0]) for p in parts[1:]]
                idx = [i - 1 if i > 0 else len(verts) + i for i in idx]
                for k in range(1, len(idx) - 1):
                    tris.append([idx[0], idx[k], idx[k + 1]])
    v = np.array(verts, float) * units_to_m
    if not z_up:
        v = v[:, [0, 2, 1]] * np.array([1, -1, 1])
    return v[np.array(tris)]


# ---------------------------------------------------------------- scene
class Scene:
    def __init__(self, objects, device=(0, 0, 1.05), name="scene", truth=None):
        self.objects = [o for o in objects if len(o.tris)]
        self.device = np.asarray(device, float)
        self.name = name
        self.truth = truth or {}
        self._build()

    def _build(self):
        self.lo = np.array([o.tris.reshape(-1, 3).min(0) for o in self.objects]) - 1e-6
        self.hi = np.array([o.tris.reshape(-1, 3).max(0) for o in self.objects]) + 1e-6
        self.v0, self.e1, self.e2, self.n = [], [], [], []
        for o in self.objects:
            t = o.tris
            e1, e2 = t[:, 1] - t[:, 0], t[:, 2] - t[:, 0]
            n = np.cross(e1, e2)
            n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), EPS)
            self.v0.append(t[:, 0]); self.e1.append(e1); self.e2.append(e2); self.n.append(n)
        self.mat = [MATERIALS[o.material] for o in self.objects]
        self.n_tris = sum(len(o.tris) for o in self.objects)

    def raycast(self, origins, dirs, skip=None):
        """origins (R,3) or (3,), dirs (R,3) unit. skip: (R,) object index each ray must ignore
        (used when a ray continues through glass). Returns dist (R,), obj (R,) or -1, normal (R,3)."""
        d = np.asarray(dirs, float)
        R = len(d)
        o = np.broadcast_to(np.asarray(origins, float), (R, 3))
        best = np.full(R, np.inf)
        obj = np.full(R, -1)
        nrm = np.zeros((R, 3))
        if R == 0:
            return best, obj, nrm
        # 1) ray vs every object's bounding box
        with np.errstate(divide="ignore", invalid="ignore"):
            inv = 1.0 / np.where(np.abs(d) < 1e-12, 1e-12, d)
        t1 = (self.lo[None] - o[:, None]) * inv[:, None]
        t2 = (self.hi[None] - o[:, None]) * inv[:, None]
        tn = np.minimum(t1, t2).max(axis=2)
        tf = np.maximum(t1, t2).min(axis=2)
        cand = (tf >= np.maximum(tn, 0))
        if skip is not None:
            m = skip >= 0
            cand[np.where(m)[0], skip[m]] = False
        # 2) exact triangles, only for candidate objects, nearest boxes first
        order = np.argsort(np.where(cand, np.maximum(tn, 0), np.inf).min(axis=0))
        for k in order:
            rays = np.where(cand[:, k] & (np.maximum(tn[:, k], 0) < best))[0]
            if len(rays) == 0:
                continue
            dd, oo = d[rays], o[rays]
            e1, e2, v0 = self.e1[k], self.e2[k], self.v0[k]
            p = np.cross(dd[:, None, :], e2[None])                 # (r, T, 3)
            det = np.einsum("tk,rtk->rt", e1, p)
            ok = np.abs(det) > EPS
            inv_det = np.where(ok, 1.0 / np.where(ok, det, 1), 0)
            s = oo[:, None, :] - v0[None]
            u = np.einsum("rtk,rtk->rt", s, p) * inv_det
            q = np.cross(s, e1[None])
            v = np.einsum("rk,rtk->rt", dd, q) * inv_det
            t = np.einsum("tk,rtk->rt", e2, q) * inv_det
            hit = ok & (u >= 0) & (v >= 0) & (u + v <= 1) & (t > 1e-6)
            t = np.where(hit, t, np.inf)
            ti = t.argmin(axis=1)
            tm = t[np.arange(len(rays)), ti]
            better = tm < best[rays]
            r = rays[better]
            best[r] = tm[better]
            obj[r] = k
            nrm[r] = self.n[k][ti[better]]
        return best, obj, nrm

    def mesh_json(self, max_tris=40000):
        """Flat triangle list for the viewer's 'true house' overlay."""
        tris = np.concatenate([o.tris for o in self.objects if o.name not in ("floor", "ceiling", "ground")])
        if len(tris) > max_tris:
            tris = tris[:max_tris]
        return np.round(tris.reshape(-1), 3).tolist()


def segment_tris(p0, p1, r0, r1=None, n=10):
    """A (tapered) cylinder between two 3D points - limbs, torsos, necks, tails."""
    r1 = r0 if r1 is None else r1
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
    ax = p1 - p0
    L = np.linalg.norm(ax)
    if L < 1e-9:
        return np.zeros((0, 3, 3))
    ax /= L
    ref = np.array([0, 0, 1.0]) if abs(ax[2]) < 0.9 else np.array([1.0, 0, 0])
    u = np.cross(ax, ref); u /= np.linalg.norm(u)
    v = np.cross(ax, u)
    a = np.linspace(0, 2 * math.pi, n, endpoint=False)
    ring = np.cos(a)[:, None] * u + np.sin(a)[:, None] * v
    A, B = p0 + r0 * ring, p1 + r1 * ring
    tris = []
    for i in range(n):
        j = (i + 1) % n
        tris += [[A[i], A[j], B[j]], [A[i], B[j], B[i]], [p0, A[j], A[i]], [p1, B[i], B[j]]]
    return np.array(tris)


_SPHERE = {}


def sphere_tris(c, r, scale=(1, 1, 1), n=8):
    """Low-poly (ellipsoidal) sphere - heads, paws."""
    if n not in _SPHERE:
        th = np.linspace(0, math.pi, n + 1)
        ph = np.linspace(0, 2 * math.pi, 2 * n, endpoint=False)
        pts = lambda i, j: np.array([math.sin(th[i]) * math.cos(ph[j]), math.sin(th[i]) * math.sin(ph[j]), math.cos(th[i])])
        tris = []
        for i in range(n):
            for j in range(2 * n):
                k = (j + 1) % (2 * n)
                a, b, c2, d = pts(i, j), pts(i, k), pts(i + 1, k), pts(i + 1, j)
                if i > 0:
                    tris.append([a, b, c2])
                if i < n - 1:
                    tris.append([a, c2, d])
        _SPHERE[n] = np.array(tris)
    return _SPHERE[n] * (r * np.asarray(scale, float)) + np.asarray(c, float)
