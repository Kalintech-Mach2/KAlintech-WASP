"""Checks for QUEEN (radar + lidar fusion). Run:  python3 -m pytest tests/test_queen.py"""
import math
import os
import sys
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", ".."))
from queen.engine import Iris, load_map, denoise, RadarSim, RADAR   # noqa: E402
from queen.background import Background                              # noqa: E402
from comb.scanner import Live                                       # noqa: E402

_runs = {}


def _map(scene="house", sensor="rplidar_c1"):
    return load_map(scene, sensor)


def _run(scene="house", seed=11, secs=60, sensor="rplidar_c1", actions=None):
    key = (scene, seed, secs, sensor, tuple(sorted((actions or {}).items())))
    if key not in _runs:
        ir = Iris(scene, sensor, seed=seed, map_pts=_map(scene, sensor), actions=actions)
        for _ in range(int(secs * 10)):
            ir.step()
        _runs[key] = ir
    return _runs[key]


def test_empty_room_is_all_background():
    bg = Background(_map())
    lv = Live("house", "rplidar_c1", seed=5, actions={"human": "off", "dog": "off"}, mode="sweep")
    lv.advance(4.0)
    r = lv.recent(4.0)
    fg = ~bg.is_background(r[:, :3])
    assert len(r) > 10000
    assert fg.mean() < 0.03                        # a few flying pixels / glass returns, nothing more
    assert (fg & denoise(r)).mean() < 0.005        # and the clump filter removes nearly all of those


def test_people_are_foreground():
    bg = Background(_map())
    lv = Live("house", "rplidar_c1", seed=5, actions={"human": "stand", "dog": "off"}, mode="follow_human")
    lv.advance(40.0)
    h = lv.cast.actors[0]
    r = lv.recent(2.0)
    near = (np.hypot(r[:, 0] - h.pos[0], r[:, 1] - h.pos[1]) < 0.35) & (r[:, 2] > 0.15) & (r[:, 2] < 2.0)   # body: not floor or ceiling
    assert near.sum() > 50
    assert (~bg.is_background(r[near, :3])).mean() > 0.8


def test_denoise_keeps_clumps_drops_strays():
    rng = np.random.default_rng(0)
    clump = rng.normal([1, 2, 1], 0.05, (200, 3))
    strays = rng.uniform([-3, -3, 0], [3, 3, 2], (30, 3))
    keep = denoise(np.vstack([clump, strays]))
    assert keep[:200].mean() > 0.95 and keep[200:].mean() < 0.15


def test_radar_merges_bodies_that_are_too_close():
    r = RadarSim(RADAR, np.random.default_rng(1), (0, 0))
    together = [(1, "human", np.array([0.0, 3.0]), np.zeros(2)), (2, "dog", np.array([0.2, 3.1]), np.zeros(2))]
    apart = [(1, "human", np.array([-1.0, 3.0]), np.zeros(2)), (2, "dog", np.array([1.0, 3.0]), np.zeros(2))]
    n_t = np.mean([len([d for d in r.scan(together) if d.truth_id]) for _ in range(300)])
    n_a = np.mean([len([d for d in r.scan(apart) if d.truth_id]) for _ in range(300)])
    assert n_t < 1.0 and n_a > 1.4


def test_lidar_is_aimed_by_radar_tracks_not_truth():
    ir = _run()
    assert ir.live.mode == "cued"
    assert ir.metrics()["cue_err_deg"] < 3.0


def test_identifies_human_and_dog_in_the_house():
    m = _run().metrics()
    assert m["accuracy_pct"] > 90 and m["decided_pct"] > 90
    assert m["time_to_id_s"]["human"] < 3 and m["time_to_id_s"]["dog"] < 5


def test_poses_are_reported():
    ir = _run(actions={"human": "sit", "dog": "lie"}, secs=40)
    poses = {t["cls"]: t["pose"] for t in ir.state()["tracks"] if t["cls"] != "checking"}
    assert poses.get("human") == "sitting" and poses.get("dog") == "lying down"


def test_still_human_reads_as_standing():
    ir = _run(actions={"human": "stand", "dog": "off"}, secs=30)
    t = [t for t in ir.state()["tracks"] if t["cls"] == "human"]
    assert t and t[0]["pose"] == "standing" and 1.6 < t[0]["height"] < 1.95


def test_operator_lock_holds_the_lidar():
    ir = Iris("house", "rplidar_c1", seed=3, map_pts=_map())
    for _ in range(30):
        ir.step()
    uid = ir.tracks()[0].id
    ir.lock(uid)
    held = 0
    for _ in range(50):
        ir.step()
        held += ir.cue_uid == uid
    assert held >= 45


def test_deterministic():
    a = Iris("studio", "rplidar_c1", seed=4, map_pts=_map("studio"))
    b = Iris("studio", "rplidar_c1", seed=4, map_pts=_map("studio"))
    for _ in range(80):
        a.step(); b.step()
    sa, sb = a.state(), b.state()
    assert [(t["uid"], t["cls"], t["x"]) for t in sa["tracks"]] == [(t["uid"], t["cls"], t["x"]) for t in sb["tracks"]]


def test_l2_cannot_see_the_dog_and_says_so():
    ir = _run(sensor="unitree_l2", seed=11, secs=40, actions={"human": "off", "dog": "lie"})
    assert not any(t["cls"] == "dog" for t in ir.state()["tracks"])      # never sees it, never guesses
