"""What does our software add? Same sensor, same room: v1 (raw) vs v2 (range boost + scan-line clean-up).
    python3 comb/tools/software_gain.py [house|studio] [sensor ...]"""
import os, sys
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", ".."))
from concurrent.futures import ProcessPoolExecutor
import numpy as np
from comb.scanner import Scanner
from comb.analysis import measure_room


def accuracy(scan):
    """Error of each point against the real surface along its own beam (glass/mirror/edge junk excluded)."""
    p = scan.points[:scan.n, :3].astype(float)
    o = scan.scene.device
    rel = p - o
    r = np.linalg.norm(rel, axis=1)
    d = rel / r[:, None]
    rt = np.concatenate([scan.scene.raycast(o, d[i:i + 10000])[0] for i in range(0, len(d), 10000)])
    e = r - rt
    good = np.isfinite(e) & (np.abs(e) < 0.5)
    return float(np.sqrt(np.mean(e[good] ** 2)) * 1000), float(np.median(np.abs(e[good])) * 1000), float(good.mean())


def run(args):
    scene, sensor, sw = args
    s = Scanner(scene, sensor, seed=1, software=sw)
    s.start()
    while s.status != "done":
        s.advance(30)
    pts = s.points[:s.n]
    m = measure_room(pts, tuple(s.scene.device)) or {}
    rms, med, frac = accuracy(s)
    far = int((np.hypot(pts[:, 0], pts[:, 1]) > 5.0).sum())
    return dict(scene=scene, sensor=sensor, v=2 if sw else 1, points=int(s.n), rms_mm=rms, median_mm=med,
                far_points=far, binned=s.counts.get("binned", 0),
                room=tuple(None if m.get(k) is None else round(m[k], 2) for k in ("width", "length", "height")))


if __name__ == "__main__":
    scene = sys.argv[1] if len(sys.argv) > 1 else "house"
    sensors = sys.argv[2:] or ["ocellus_2", "ocellus_21", "ocellus_3", "rplidar_c1"]
    jobs = [(scene, se, sw) for se in sensors for sw in (False, True)]
    with ProcessPoolExecutor(int(os.environ.get("JOBS", 2))) as ex:
        for r in ex.map(run, jobs):
            print(f"{r['sensor']:13s} v{r['v']}  pts {r['points']:7,d}  beyond5m {r['far_points']:6,d}  "
                  f"error rms {r['rms_mm']:5.1f} mm  median {r['median_mm']:5.1f} mm  room {r['room']}")
