"""Tune the tracker: try settings over several random seeds, print the averages.

    python3 tools/sweep.py busy
"""
import itertools
import sys
import os
import numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", ".."))
from sentry.engine import Engine  # noqa: E402

scenario = sys.argv[1] if len(sys.argv) > 1 else "busy"
qs = [float(v) for v in (sys.argv[2].split(",") if len(sys.argv) > 2 else ["0.5", "1", "2", "4", "8", "16"])]
confirms = [3, 4]
seeds = range(1, 6)
print(f"{scenario}: q  confirm |  trk_rmse  improve%  id_changes  false  coverage%  on_target%")
for q, c in itertools.product(qs, confirms):
    rows = []
    for s in seeds:
        e = Engine(scenario, seed=s)
        e.tracker.q, e.tracker.confirm_hits = q, c
        for _ in range(600):
            e.step()
        st = e.stats()
        rows.append([st["trk_rmse"], st["improvement"], st["id_changes"], st["false_tracks"],
                     st["coverage"], st["on_target"]])
    m = np.nanmean(np.array(rows, dtype=float), axis=0)
    print(f"{q:7.1f} {c:4d}    | {m[0]:8.3f}  {m[1]:7.1f}  {m[2]:9.1f}  {m[3]:6.1f}  {m[4]:8.1f}  {m[5]:9.1f}")
