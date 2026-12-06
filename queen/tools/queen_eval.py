"""Score QUEEN over several seeds / scenes / lidars.  python3 queen/tools/queen_eval.py [seconds]"""
import os, sys, json
from concurrent.futures import ProcessPoolExecutor
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", ".."))
from queen.engine import Iris, load_map


def run(args):
    scene, sensor, seed, secs = args
    ir = Iris(scene, sensor, seed=seed, map_pts=load_map(scene, sensor))
    for _ in range(int(secs * 10)):
        ir.step()
    m = ir.metrics()
    s = ir.score
    return dict(scene=scene, sensor=sensor, seed=seed, **m, wrong_ticks=s["wrong"],
                flips=sum(1 for e in ir.events if "(was " in e["msg"]))


if __name__ == "__main__":
    secs = float(sys.argv[1]) if len(sys.argv) > 1 else 120
    jobs = [(sc, se, seed, secs) for sc in ("house", "studio") for se in ("rplidar_c1",) for seed in (11, 12, 13, 14)]
    jobs += [("house", "unitree_l2", 11, secs)]
    for sc, se in {(j[0], j[1]) for j in jobs}:
        load_map(sc, se)                                   # build caches once
    with ProcessPoolExecutor(4) as ex:
        for r in ex.map(run, jobs):
            print(json.dumps(r))
