"""Side views of the human + dog as each lidar sees them (follow mode). Run: python3 comb/tools/body_views.py out.png"""
import sys, numpy as np, math
sys.path.insert(0, __import__("os").path.join(__import__("os").path.dirname(__file__), "..", ".."))
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
from comb.scanner import Live
cases = [("human","walk"),("human","sit"),("human","stand"),("dog","walk"),("dog","sit"),("dog","lie")]
fig, axes = plt.subplots(2, 6, figsize=(18, 7.2), facecolor="#0b0f14")
for row, (sensor, persist, run) in enumerate([("rplidar_c1", 2.5, 30.0), ("unitree_l2", 1.0, 30.0)]):
    for col, (who, act) in enumerate(cases):
        other = "dog" if who == "human" else "human"
        lv = Live("house", sensor, seed=3, actions={who: act, other: "off"}, mode="follow_" + who)
        lv.advance(run - persist); lv.chunks = []           # warm up: walk to the spot, aim
        a = next(x for x in lv.cast.actors if x.name == who)
        ts, ps = [], []
        for _ in range(int(round(persist / 0.02))):
            lv.advance(0.02); lv.cast.update(lv.t); ts.append(lv.t); ps.append(a.pos.copy())
        ts, ps = np.array(ts), np.array(ps)
        r = lv.recent(persist)
        tp = lv.t - r[:, 4]
        # motion-compensate: shift each point by where the body was when it was hit (SENTRY knows the velocity)
        cx, cy = np.interp(tp, ts, ps[:,0]), np.interp(tp, ts, ps[:,1])
        off = r[:, :2] - np.c_[cx, cy]
        keep = (np.hypot(*off.T) < (0.75 if who == "human" else 0.6)) & (r[:,2] > 0.03) & (r[:,2] < 2.0)
        p, off = r[keep], off[keep]
        c = ps[-1]
        dev = np.array(lv.scene.device[:2]); los = c - dev; los /= np.linalg.norm(los)
        side = np.array([-los[1], los[0]])
        h = off @ side
        ax = axes[row, col]; ax.set_facecolor("#0b0f14")
        ax.scatter(h, p[:,2], s=3 if sensor=="unitree_l2" else 5, c=p[:,4], cmap="autumn_r", vmin=0, vmax=persist)
        ax.set_xlim(-0.8, 0.8); ax.set_ylim(0, 2.0); ax.set_aspect("equal")
        ax.set_xticks([]); ax.tick_params(colors="#7a8794", labelsize=7)
        for s in ax.spines.values(): s.set_color("#1d2630")
        if col: ax.set_yticks([])
        else: ax.set_ylabel(("RPLIDAR C1  (2D on pan)" if row == 0 else "Unitree L2  (3D)") + "\nheight (m)", color="#c9d4de", fontsize=9)
        note = "  (below L2 view)" if (p[:,2] < 2.0).sum() < 20 else ""
        ax.set_title(f"{who} {act}  ·  {len(p)} pts in {persist:g}s{note}", color="#c9d4de", fontsize=9)
fig.suptitle("KALINTECH COMB · what a person and a dog look like to the lidar (follow mode, newest = white, oldest = red)", color="#e6edf3", fontsize=12)
plt.tight_layout(rect=(0,0,1,0.95)); plt.savefig(sys.argv[1], dpi=110, facecolor=fig.get_facecolor())
