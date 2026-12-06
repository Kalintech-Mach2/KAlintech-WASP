"""OCELLUS 2 (pretend hardware, full serial path): v1 = plain firmware + raw points, v2 = range boost + clean-up.
    python3 ocellus/tools/ocellus_software_gain.py"""
import os, sys
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", ".."))
import numpy as np
from ocellus.link import EmuLink
from ocellus import session
from ocellus.calib import Calib
from comb.analysis import measure_room

for scene in (sys.argv[1:] or ["house", "studio"]):
    link = EmuLink(scene, seed=2, speed=400)
    cal, *_ = session.calibrate_range(link, [0.3, 0.5, 0.75, 1, 1.5, 2, 3], calib=Calib())
    cal, _ = session.level(link, float(link.dev.true["height_m"]), cal)
    for boost, clean in ((False, False), (True, True)):
        s = session.ScanSession(link, cal, boost=boost, cleanup=clean)
        pts = s.run(timeout=600)
        m = measure_room(pts, (0, 0, cal.height_m)) or {}
        o = np.array([0, 0, cal.height_m]); rel = pts[:, :3] - o
        r = np.linalg.norm(rel, axis=1); d = rel / r[:, None]
        rt = np.concatenate([link.dev.scene.raycast(link.dev.scene.device, d[i:i + 10000])[0] for i in range(0, len(d), 10000)])
        e = r - rt; g = np.isfinite(e) & (np.abs(e) < 0.5)
        far = int((np.hypot(pts[:, 0], pts[:, 1]) > 5).sum())
        print(f"{scene:7s} {'v2' if boost else 'v1'}  points {len(pts):7,d}  beyond 5 m {far:6,d}  "
              f"median error {np.median(np.abs(e[g])) * 1000:5.1f} mm  room "
              + str(tuple(None if m.get(k) is None else round(m[k], 2) for k in ("width", "length", "height"))))
