"""Long-run ID check: python3 tools/idcheck.py room 10 600  (scenario, seeds, seconds)"""
import sys, os
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", ".."))
from sentry.engine import Engine
sc = sys.argv[1]; n = int(sys.argv[2]); secs = float(sys.argv[3])
tot = {"id_changes": 0, "false_tracks": 0}
for seed in range(1, n + 1):
    e = Engine(sc, seed=seed)
    for _ in range(int(secs / e.dt)):
        e.step()
    st = e.stats()
    tot["id_changes"] += st["id_changes"]; tot["false_tracks"] += st["false_tracks"]
    print(f"seed {seed:2d}: ID changes {st['id_changes']:3d}  false {st['false_tracks']}  coverage {st['coverage']:.1f}%  err {st['trk_rmse']:.3f} vs {st['raw_rmse']:.3f}  on-target {st['on_target']:.0f}%")
print(sc, "TOTAL over", n, "x", secs, "s:", tot)
