"""Side-by-side map scans of the house for several sensors (top view of a 1.2-1.6 m slice + a far-wall close-up).
    python3 comb/tools/sensor_compare.py out.png ocellus_2 ocellus_21 ocellus_3"""
import os, sys
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", ".."))
import numpy as np
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
from comb.scanner import Scanner, load_sensor

out, sensors = sys.argv[1], sys.argv[2:] or ["ocellus_2", "ocellus_21", "ocellus_3"]
fig, ax = plt.subplots(2, len(sensors), figsize=(5.6 * len(sensors), 10.5), facecolor="#0b0f14",
                       gridspec_kw={"height_ratios": [1.45, 1]})
for i, key in enumerate(sensors):
    s = Scanner("house", key, seed=1); s.start()
    while s.status != "done":
        s.advance(30)
    p = s.points[:s.n]
    band = p[(p[:, 2] > 1.2) & (p[:, 2] < 1.6)]
    sp = load_sensor(key)
    for row in range(2):
        a = ax[row, i]; a.set_facecolor("#0b0f14"); a.set_aspect("equal")
        for sd in a.spines.values(): sd.set_color("#1d2630")
        a.tick_params(colors="#7a8794", labelsize=7)
    a = ax[0, i]
    a.scatter(band[:, 0], band[:, 1], s=0.3, c="#5ad1ff", alpha=0.6)
    a.set_xlim(-3.3, 3.3); a.set_ylim(-0.8, 7.4)
    a.set_title(f"{sp['name'].split(' on ')[0]}\n{s.n:,} points · {s.total_time / 60:.1f} min · {sp.get('price', '')}",
                color="#e6edf3", fontsize=10)
    a.plot([0], [0], "o", color="#b892ff")
    a = ax[1, i]                                      # far wall (y = 6.5 m), 1.2-1.6 m high, seen from above
    wall = band[(band[:, 1] > 5.9) & (band[:, 1] < 7.1) & (band[:, 0] > 0.6) & (band[:, 0] < 2.6)]
    a.scatter(wall[:, 0], wall[:, 1], s=1.2, c="#5ad1ff")
    a.axhline(6.5, color="#ff5d6c", lw=0.8, ls="--")
    a.set_xlim(0.6, 2.6); a.set_ylim(5.9, 7.1)
    sd = np.std(wall[np.abs(wall[:, 1] - 6.5) < 0.4, 1]) if len(wall) > 10 else float("nan")
    a.set_title(f"close-up: far wall 6.5 m away (red = true)  ·  spread ±{sd * 100:.0f} cm" if np.isfinite(sd)
                else "close-up: far wall 6.5 m away: out of range, not seen", color="#c9d4de", fontsize=9)
fig.suptitle("KAlintech lidar roadmap: same house, same pan mount", color="#e6edf3", fontsize=13)
plt.tight_layout(rect=(0, 0, 1, 0.96)); plt.savefig(out, dpi=100, facecolor=fig.get_facecolor())
