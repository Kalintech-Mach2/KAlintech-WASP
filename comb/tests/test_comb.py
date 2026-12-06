"""Checks for COMB. Run:  python3 tests/test_comb.py"""
import math
import os
import sys
import tempfile
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", ".."))
from comb.geometry import Obj, Scene, box_tris, cylinder_tris, transform, load_obj   # noqa: E402
from comb.scenes import load_scene, list_scenes, wall, ITEMS                          # noqa: E402
from comb.scanner import Scanner, list_sensors                                         # noqa: E402
from comb.analysis import measure_room, ply_bytes, voxel_downsample                   # noqa: E402

_cache = {}


def scan(scene="house", sensor="stl19p", seed=1, people=False, effects=True):
    key = (scene, sensor, seed, people, effects)
    if key not in _cache:
        s = Scanner(scene, sensor, seed=seed, people=people, effects=effects)
        s.start()
        while s.status != "done":
            s.advance(1.0)
        _cache[key] = s
    return _cache[key]


# ---------------------------------------------------------------- geometry
def test_ray_hits_box_face_with_correct_normal():
    sc = Scene([Obj("wall", box_tris((-5, 3, -5), (5, 3.1, 5)))], device=(0, 0, 0))
    d, o, n = sc.raycast((0, 0, 0), np.array([[0, 1.0, 0], [0, -1.0, 0]]))
    assert abs(d[0] - 3.0) < 1e-9 and o[0] == 0 and abs(abs(n[0][1]) - 1) < 1e-9
    assert not np.isfinite(d[1]) and o[1] == -1


def test_ray_hits_cylinder_at_its_radius():
    sc = Scene([Obj("pole", cylinder_tris(0, 4, -1, 1, 0.5, n=64))], device=(0, 0, 0))
    d, _, _ = sc.raycast((0, 0, 0), np.array([[0, 1.0, 0]]))
    assert abs(d[0] - 3.5) < 0.005


def test_nearest_object_wins_and_skip_works():
    sc = Scene([Obj("far", box_tris((-5, 5, -5), (5, 5.1, 5))), Obj("near", box_tris((-1, 2, -1), (1, 2.1, 1)))])
    d, o, _ = sc.raycast((0, 0, 0), np.array([[0, 1.0, 0]]))
    assert o[0] == 1 and abs(d[0] - 2.0) < 1e-9
    d, o, _ = sc.raycast((0, 0, 0), np.array([[0, 1.0, 0]]), skip=np.array([1]))
    assert o[0] == 0 and abs(d[0] - 5.0) < 1e-9


def test_rotation_turns_items():
    t = transform(box_tris((0, 0, 0), (1, 0.1, 1)), (0, 0, 0), 90)
    v = t.reshape(-1, 3)
    assert v[:, 1].max() > 0.99 and v[:, 0].max() < 1e-9      # 1 m along x became 1 m along y


def test_wall_door_lets_rays_through():
    parts = wall((-3, 0), (3, 0), openings=[{"at": 2.5, "width": 1.0, "bottom": 0, "top": 2.0}])
    sc = Scene([Obj(f"w{i}", tr) for i, (tr, _) in enumerate(parts)], device=(0, -2, 1))
    d, _, _ = sc.raycast((0, -2, 1), np.array([[0, 1.0, 0], [0.6, 0.8, 0]]))
    assert not np.isfinite(d[0])                       # through the door
    assert np.isfinite(d[1])                           # hits the wall beside it


def test_obj_loader_round_trip():
    tris = cylinder_tris(0, 0, 0, 500, 100, n=12)       # in mm, like a Fusion export
    with tempfile.NamedTemporaryFile("w", suffix=".obj", delete=False) as f:
        for t in tris:
            for v in t:
                f.write("v %f %f %f\n" % tuple(v))
        for i in range(len(tris)):
            f.write("f %d/1 %d/1 %d/1\n" % (3 * i + 1, 3 * i + 2, 3 * i + 3))
    back = load_obj(f.name, 0.001)
    os.unlink(f.name)
    assert back.shape == tris.shape and np.allclose(back, tris * 0.001)


def test_every_scene_and_library_item_builds():
    for name in list_scenes():
        sc = load_scene(name)
        assert sc.n_tris > 100
        inside = (sc.lo <= sc.device).all(1) & (sc.hi >= sc.device).all(1)
        assert not inside.any(), f"{name}: device is inside an object"
    for name, fn in ITEMS.items():
        assert len(fn()) > 0, name


# ---------------------------------------------------------------- scanning
def test_scan_timing_per_sensor():
    t = {k: Scanner("studio", k).total_time for k in list_sensors()}
    assert 150 <= t["stl19p"] <= 210 and 150 <= t["rplidar_c1"] <= 210 and t["unitree_l2"] < 10


def test_step_size_does_not_change_the_result():
    a, b = Scanner("studio", seed=3, people=True), Scanner("studio", seed=3, people=True)
    a.start(); b.start()
    for _ in range(200):
        a.advance(0.05)
    b.advance(10.0)
    assert a.n == b.n and np.allclose(a.points[:a.n], b.points[:b.n])


def test_full_scan_quality():
    st = scan().stats()
    assert st["points"] > 150_000 and st["dropout_pct"] < 5 and 8 < st["range_noise_mm"] < 20


def test_room_measured_from_points_alone():
    for scene, sensor, seed in [("house", "stl19p", 1), ("house", "rplidar_c1", 2), ("studio", "stl19p", 3)]:
        s = scan(scene, sensor, seed, people=True)
        m = measure_room(s.points[:s.n], tuple(s.scene.device))
        t = s.scene.truth
        for k in ("width", "length", "height"):
            assert abs(m[k] - t[k]) < 0.02, (scene, sensor, k, m[k], t[k])


def test_fixed_3d_lidar_admits_it_cannot_see_the_floor():
    s = scan("house", "unitree_l2")
    m = measure_room(s.points[:s.n], tuple(s.scene.device))
    assert m["height"] is None and abs(m["width"] - 6.0) < 0.02


def test_ideal_sensor_has_no_artefacts():
    st = scan(effects=False).stats()
    assert all(v == 0 for v in st["artefacts"].values()), st["artefacts"]


def test_window_shows_the_garden():
    s = scan()
    p = s.points[:s.n]
    outside = p[(p[:, 1] > 7.5) & (p[:, 0] > -2.9) & (p[:, 0] < 2.9)]      # the white shed, ~9 m out
    assert len(outside) > 100 and s.counts["glass_through"] > 0


def test_mirror_creates_phantom_points_behind_the_wall():
    s = scan()
    p = s.points[:s.n]
    # nothing real exists in this region: it's behind the living room's left wall and in front of the hallway
    phantom = p[(p[:, 0] < -3.2) & (p[:, 1] > -0.4) & (p[:, 1] < 2.8) & (p[:, 2] > 0.3)]
    assert len(phantom) > 200
    q = scan(effects=False).points[:scan(effects=False).n]
    assert len(q[(q[:, 0] < -3.2) & (q[:, 1] > -0.4) & (q[:, 1] < 2.8) & (q[:, 2] > 0.3)]) == 0


def test_walking_person_leaves_a_ghost():
    with_p, without = scan(people=True), scan(people=False)
    assert with_p.counts["person"] > 200 and without.counts["person"] == 0


def test_points_lie_on_real_surfaces_when_ideal():
    s = scan(effects=False)
    p = s.points[:s.n, :3]
    sample = p[np.random.default_rng(0).choice(len(p), 400, replace=False)]
    dirs = sample - s.scene.device
    r = np.linalg.norm(dirs, axis=1)
    d, _, _ = s.scene.raycast(s.scene.device, dirs / r[:, None])
    assert np.percentile(np.abs(d - r), 95) < 0.06        # within the noise


def test_ply_export():
    s = scan()
    head, _, body = ply_bytes(s.points[:s.n]).partition(b"end_header\n")
    assert f"element vertex {s.n}".encode() in head and len(body) == s.n * 16


def test_voxel_downsample_reduces_points():
    s = scan()
    v = voxel_downsample(s.points[:s.n], 0.05)
    assert 0.05 * s.n < len(v) < 0.8 * s.n


if __name__ == "__main__":
    tests = [(n, f) for n, f in sorted(globals().items()) if n.startswith("test_")]
    failed = 0
    for name, fn in tests:
        try:
            fn()
            print(f"PASS  {name}")
        except AssertionError as ex:
            failed += 1
            print(f"FAIL  {name}: {ex}")
    print(f"\n{len(tests) - failed}/{len(tests)} passed")
    sys.exit(1 if failed else 0)


# ---------------------------------------------------------------- actors (human + dog)
from comb.actors import Cast
from comb.scanner import Live
from comb.scenes import load_scene


def _zmin(actor):
    return min(float(tr[..., 2].min()) for tr, _ in actor.mesh() if len(tr))


def _zmax(actor):
    return max(float(tr[..., 2].max()) for tr, _ in actor.mesh() if len(tr))


def _posed(scene, who, action, t=40.0):
    c = Cast(load_scene(scene).actors_spec, {who: action, ("dog" if who == "human" else "human"): "off"})
    c.update(t)
    return next(a for a in c.actors if a.name == who)


def test_every_pose_stands_on_the_floor_at_a_sensible_height():
    for scene in ("house", "studio"):
        for who, action, lo, hi in [("human", "stand", 1.7, 1.9), ("human", "sit", 1.2, 1.45),
                                    ("human", "walk", 1.65, 1.9), ("dog", "sit", 0.75, 1.0),
                                    ("dog", "lie", 0.3, 0.5), ("dog", "walk", 0.6, 0.95)]:
            a = _posed(scene, who, action)
            assert a.pose == action, (scene, who, action, a.pose)
            assert -0.04 <= _zmin(a) <= 0.08   # a shoe may clip the floor by a few cm, (scene, who, action, _zmin(a))
            assert lo <= _zmax(a) <= hi, (scene, who, action, _zmax(a))


def test_routine_cycles_through_every_activity_without_teleporting():
    c = Cast(load_scene("house").actors_spec)
    seen = {a.name: set() for a in c.actors}
    last = {a.name: a.pos.copy() for a in c.actors}
    t = 0.0
    while t < 130:
        t += 0.1
        c.update(t)
        for a in c.actors:
            seen[a.name].add(a.pose)
            assert np.hypot(*(a.pos - last[a.name])) <= a.speed * 0.1 + 1e-6   # never faster than walking
            last[a.name] = a.pos.copy()
            assert -180 <= a.heading <= 180
    assert seen["human"] >= {"walk", "sit", "stand"} and seen["dog"] >= {"walk", "sit", "lie"}


def test_cast_motion_does_not_depend_on_update_rate():
    a, b = Cast(load_scene("house").actors_spec), Cast(load_scene("house").actors_spec)
    for i in range(1, 501):
        a.update(i * 0.05)
    b.update(25.0)
    for x, y in zip(a.actors, b.actors):
        assert np.allclose(x.pos, y.pos) and x.pose == y.pose


def test_actors_switch_off_completely():
    s = Scanner("studio", "rplidar_c1", seed=2, actors={"human": "off", "dog": "off"})
    s.start(); s.advance(20)
    assert s.counts["actor"] == 0


# ---------------------------------------------------------------- live mode
def test_live_points_fade_out_after_persist():
    lv = Live("house", "rplidar_c1", seed=1, actions={"human": "walk", "dog": "sit"}, mode="sweep")
    lv.advance(4.0)
    r = lv.recent(1.0)
    assert len(r) > 1000 and r[:, 4].min() >= 0 and r[:, 4].max() <= 1.0 + 1e-6
    assert len(lv.recent(3.0)) > 2 * len(r)


def test_follow_mode_puts_more_laser_on_the_target_than_sweep():
    hits = {}
    for mode in ("sweep", "follow_human"):
        lv = Live("house", "rplidar_c1", seed=4, actions={"human": "walk", "dog": "off"}, mode=mode)
        lv.advance(8.0)
        hits[mode] = lv.engine.counts["actor"]
    assert hits["follow_human"] > 1.5 * hits["sweep"]


def test_live_is_deterministic_and_step_independent():
    a = Live("studio", "rplidar_c1", seed=7, actions={"human": "routine", "dog": "routine"}, mode="follow_dog")
    b = Live("studio", "rplidar_c1", seed=7, actions={"human": "routine", "dog": "routine"}, mode="follow_dog")
    for _ in range(60):
        a.advance(0.05)
    b.advance(3.0)
    ra, rb = a.recent(10), b.recent(10)
    assert len(ra) == len(rb) and np.allclose(ra, rb)


def test_live_works_with_the_3d_lidar():
    lv = Live("house", "unitree_l2", seed=1, actions={"human": "sit", "dog": "lie"}, mode="sweep")
    lv.advance(1.0)
    assert len(lv.recent(2.0)) > 5000 and lv.engine.counts["actor"] > 0


# ---------------------------------------------------------------- KAlintech software v2
def _scan_err(scene, sensor, software):
    s = Scanner(scene, sensor, seed=1, software=software)
    s.start()
    while s.status != "done":
        s.advance(30)
    p = s.points[:s.n, :3].astype(float)
    o = s.scene.device
    rel = p - o
    r = np.linalg.norm(rel, axis=1)
    d = rel / r[:, None]
    rt = np.concatenate([s.scene.raycast(o, d[i:i + 10000])[0] for i in range(0, len(d), 10000)])
    e = np.abs(r - rt)
    e = e[np.isfinite(e) & (e < 0.5)]
    far = int((np.hypot(p[:, 0], p[:, 1]) > 5.0).sum())
    return float(np.median(e)), far


def test_v2_cleanup_halves_typical_error():
    e1, _ = _scan_err("studio", "ocellus_2", False)
    e2, _ = _scan_err("studio", "ocellus_2", True)
    assert e2 < 0.6 * e1


def test_v2_range_boost_sees_further():
    _, f1 = _scan_err("house", "ocellus_2", False)
    _, f2 = _scan_err("house", "ocellus_2", True)
    assert f2 > 10 * max(f1, 1)


def test_cleanup_keeps_edges():
    from comb.clean import smooth_scanline
    from comb.scanner import load_sensor
    sp = load_sensor("ocellus_2")
    # a wall at 3 m with a box edge in front of it (step of 0.6 m), seen along one scan line
    ang = np.radians(np.linspace(-20, 20, 81))
    r = np.where(ang < 0, 2.4, 3.0)
    pts = np.c_[np.zeros_like(ang), r * np.cos(ang), 1.05 + r * np.sin(ang)]
    out = smooth_scanline(pts, (0, 0, 1.05), sp)
    rr = np.linalg.norm(out - [0, 0, 1.05], axis=1)
    assert np.all(np.abs(rr[ang < -0.02] - 2.4) < 0.01) and np.all(np.abs(rr[ang > 0.02] - 3.0) < 0.01)
