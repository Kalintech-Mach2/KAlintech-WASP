"""Checks for the tracker. Run:  python3 tests/test_sentry.py   (or: python3 -m pytest tests)"""
import math
import os
import sys
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", ".."))
from sentry.kalman import CVKalman                       # noqa: E402
from sentry.sim import SimSensor, SensorConfig, Target, polar_cov  # noqa: E402
from sentry.tracker import Tracker                        # noqa: E402
from sentry.threat import assess, ThreatConfig           # noqa: E402
from sentry.mount import PanMount                         # noqa: E402
from sentry.engine import Engine                          # noqa: E402


def run(scenario, seconds=60, seed=1):
    e = Engine(scenario, seed=seed)
    for _ in range(int(seconds / e.dt)):
        e.step()
    return e


# ---------------------------------------------------------------- Kalman filter
def test_kalman_learns_velocity():
    rng = np.random.default_rng(0)
    R = np.eye(2) * 0.05 ** 2
    kf = CVKalman(0, 2, R, q=0.01)
    for k in range(1, 60):
        t = k * 0.1
        kf.predict(0.1)
        kf.update((1.0 * t + rng.normal(0, .05), 2 + 0.5 * t + rng.normal(0, .05)), R)
    assert abs(kf.x[2] - 1.0) < 0.15 and abs(kf.x[3] - 0.5) < 0.15, kf.x


def test_kalman_beats_raw_measurements():
    rng = np.random.default_rng(1)
    R = np.eye(2) * 0.1 ** 2
    kf = CVKalman(0, 0, R, q=0.05)
    raw, filt = [], []
    for k in range(1, 300):
        truth = np.array([0.5 * k * 0.1, 1.0])
        z = truth + rng.normal(0, 0.1, 2)
        kf.predict(0.1)
        kf.update(z, R)
        if k > 30:
            raw.append(np.sum((z - truth) ** 2))
            filt.append(np.sum((kf.x[:2] - truth) ** 2))
    assert math.sqrt(np.mean(filt)) < 0.7 * math.sqrt(np.mean(raw))


def test_covariance_stays_symmetric_positive():
    kf = CVKalman(1, 1, np.eye(2) * 0.01)
    for _ in range(500):
        kf.predict(0.1)
        kf.update((1, 1), np.eye(2) * 0.01)
    assert np.allclose(kf.P, kf.P.T)
    assert np.all(np.linalg.eigvalsh(kf.P) > 0)


def test_polar_cov_shape():
    # straight ahead at 5 m: range error is along y, bearing error spreads along x
    C = polar_cov(5.0, 0.0, 0.1, math.radians(2))
    assert C[1, 1] > 0.0099 and C[0, 0] > C[1, 1]


# ---------------------------------------------------------------- sensor
def test_sensor_respects_fov_and_cap():
    rng = np.random.default_rng(2)
    s = SimSensor(SensorConfig(pd=1.0, clutter_per_scan=0, max_reports=3), rng)
    behind = Target(1, "x", np.array([0.0, -2.0]))
    wide = Target(2, "x", np.array([5.0, 0.5]))          # ~84 deg off boresight
    assert s.scan([behind, wide]) == []
    many = [Target(i, "x", np.array([0.3 * i - 1, 3.0])) for i in range(6)]
    assert len(s.scan(many)) == 3


# ---------------------------------------------------------------- tracker
def test_track_confirms_then_deletes():
    confirmed = 0
    for seed in range(50):
        rng = np.random.default_rng(seed)
        s = SimSensor(SensorConfig(pd=1.0, clutter_per_scan=0, max_reports=None), rng)
        tgt = Target(1, "p", np.array([0.0, 3.0]), waypoints=[(2, 3)], loop=False, speed=0.5)
        tr = Tracker()
        for k in range(6):
            tgt.step(0.1, rng)
            tr.step(s.scan([tgt]), k * 0.1, 0.1)
        confirmed += len(tr.confirmed()) == 1
        for k in range(20):                               # target vanishes
            tr.step([], 1 + k * 0.1, 0.1)
        assert tr.tracks == []
    assert confirmed >= 48, confirmed                     # ~1% gate misses are expected


def test_filter_is_consistent_nis():
    """Normalised innovation squared should average ~2 (chi-square, 2 dof) if the
    filter's uncertainty matches reality. Too high = overconfident, too low = too cautious."""
    import copy
    nis = []
    for seed in range(100):
        rng = np.random.default_rng(seed)
        s = SimSensor(SensorConfig(pd=1.0, clutter_per_scan=0, max_reports=None), rng)
        tgt = Target(1, "p", np.array([-2.0, 3.0]), waypoints=[(2, 3)], loop=False, speed=0.8)
        tr = Tracker(q=0.5)
        for k in range(40):
            tgt.step(0.1, rng)
            d = s.scan([tgt])
            if k > 5 and tr.tracks:
                kf = copy.deepcopy(tr.tracks[0].kf)
                kf.predict(0.1)
                nis.append(kf.mahalanobis2((d[0].x, d[0].y), d[0].R))
            tr.step(d, k * 0.1, 0.1)
    assert 1.5 < np.mean(nis) < 2.6, np.mean(nis)


def test_clutter_alone_makes_no_confirmed_tracks():
    rng = np.random.default_rng(4)
    s = SimSensor(SensorConfig(clutter_per_scan=1.0, max_reports=None), rng)
    tr = Tracker()
    confirmed_ever = 0
    for k in range(600):
        tr.step(s.scan([]), k * 0.1, 0.1)
        confirmed_ever = max(confirmed_ever, len(tr.confirmed()))
    assert confirmed_ever <= 1


# ---------------------------------------------------------------- threat
def test_threat_head_on_is_high_and_receding_is_low():
    cfg = ThreatConfig()
    incoming = assess(0, 2.5, 0, -1.5, cfg)
    leaving = assess(0, 2.5, 0, +1.5, cfg)
    assert incoming["level"] == "HIGH", incoming
    assert leaving["level"] == "LOW", leaving
    assert abs(incoming["t_cpa"] - 2.5 / 1.5) < 1e-6 and incoming["d_cpa"] < 1e-6


def test_threat_cpa_for_a_miss():
    t = assess(-3, 3, 1, 0, ThreatConfig())          # passes 3 m in front, side-on
    assert abs(t["t_cpa"] - 3) < 1e-6 and abs(t["d_cpa"] - 3) < 1e-6
    assert t["level"] != "HIGH"


def test_threat_hysteresis():
    from sentry.threat import hold_level
    cfg = ThreatConfig()
    assert hold_level(72, "LOW", cfg) == "HIGH"          # up straight away
    assert hold_level(66, "HIGH", cfg) == "HIGH"         # small dip: hold
    assert hold_level(55, "HIGH", cfg) == "MEDIUM"       # clear drop: downgrade
    assert hold_level(35, "MEDIUM", cfg) == "MEDIUM"
    assert hold_level(20, "MEDIUM", cfg) == "LOW"


def test_inside_zone_is_always_high():
    assert assess(0.3, 0.5, 0, 0, ThreatConfig())["level"] == "HIGH"


# ---------------------------------------------------------------- mount
def test_mount_respects_rate_and_accel_limits():
    m = PanMount(max_rate=100, max_accel=500)
    prev_rate, peak = 0, 0
    for _ in range(300):
        m.step(60, 0, 0.01)
        assert abs(m.rate - prev_rate) <= 500 * 0.01 + 1e-9
        prev_rate, peak = m.rate, max(peak, abs(m.rate))
    assert peak <= 100 + 1e-9 and abs(m.angle - 60) < 0.5 and m.on_target()


def test_mount_follows_moving_target():
    m = PanMount()
    ang = -30.0
    for _ in range(400):
        ang += 20 * 0.01                                 # target sweeps at 20 deg/s
        m.step(ang, 20, 0.01)
    assert abs(m.error) < 0.5


# ---------------------------------------------------------------- whole system
def test_intruder_scenario_end_to_end():
    e = run("intruder", 60)
    st = e.stats()
    assert st["trk_rmse"] < st["raw_rmse"]
    assert st["coverage"] > 95 and st["false_tracks"] == 0 and st["id_changes"] == 0
    assert any(ev["level"] == "alert" for ev in e.events), "intruder never raised a HIGH alert"


def test_crossing_keeps_identities():
    total = sum(run("crossing", 120, seed=s).stats()["id_changes"] for s in range(1, 5))
    assert total == 0, total


def test_busy_scene_is_mostly_clean():
    st = run("busy", 60).stats()
    assert st["coverage"] > 95 and st["false_tracks"] <= 3


def test_deterministic_with_seed():
    a, b = run("room", 20, seed=7), run("room", 20, seed=7)
    assert a.stats()["trk_rmse"] == b.stats()["trk_rmse"]


def test_snapshot_is_json():
    import json
    e = run("busy", 5)
    e.command("spawn")
    e.command("noise", scale=2.0)
    e.step()
    json.dumps(e.snapshot())


# ---------------------------------------------------------------- assignment (the bug found 5 Dec)
def test_assignment_lets_a_junk_track_go_unmatched():
    """Plain 'match as many as possible' Hungarian let a weak tentative track (row 2) take a
    detection and push both real tracks onto the wrong ones. With a 'no match' option it can't."""
    from sentry.assign import assign_with_misses, hungarian, BIG
    C = np.array([[2.0, 6.2, BIG],
                  [BIG, 0.2, 10.2],
                  [37.8, BIG, BIG]])
    assert sorted(assign_with_misses(C, 16.3)) == [(0, 0), (1, 1)]
    assert sorted((int(r), int(c)) for r, c in hungarian(C)) != [(0, 0), (1, 1)]   # the old behaviour


def test_assignment_matches_brute_force():
    import itertools
    from sentry.assign import assign_with_misses, BIG
    rng = np.random.default_rng(5)
    for _ in range(200):
        n, m = int(rng.integers(1, 5)), int(rng.integers(1, 5))
        C = rng.uniform(0, 12, (n, m))
        C[rng.random((n, m)) < 0.4] = BIG
        miss = 8.0
        got = assign_with_misses(C, miss)
        cost = sum(C[r, c] for r, c in got) + miss * (n - len(got))
        best = np.inf
        for perm in itertools.product(*[list(range(m)) + [None]] * n):
            cols = [c for c in perm if c is not None]
            if len(set(cols)) != len(cols) or any(c is not None and C[r, c] >= BIG for r, c in enumerate(perm)):
                continue
            best = min(best, sum(C[r, c] if c is not None else miss for r, c in enumerate(perm)))
        assert abs(cost - best) < 1e-9


# ---------------------------------------------------------------- ID keeping
def test_id_kept_when_target_leaves_view_and_returns():
    rng = np.random.default_rng(6)
    s = SimSensor(SensorConfig(pd=1.0, clutter_per_scan=0, max_reports=None), rng)
    tr = Tracker(coverage=s.covers)
    # walk right, out of the 120 deg view, pause, then walk back in
    tgt = Target(1, "person", np.array([1.0, 2.5]), waypoints=[(4.5, 1.2), (4.5, 1.1), (1.0, 2.5)],
                 loop=False, speed=0.8)
    ids, t = set(), 0.0
    while tgt.alive and t < 40:
        t += 0.1
        tgt.step(0.1, rng)
        tr.step(s.scan([tgt]), t, 0.1)
        ids |= {k.id for k in tr.confirmed() if not k.out_of_view}
    assert ids == {1}, ids


def test_no_duplicate_track_on_one_person():
    for seed in range(5):
        e = Engine("room", seed=seed)
        for _ in range(600):
            e.step()
            vis = [k for k in e.tracker.confirmed() if not k.out_of_view]
            for i, a in enumerate(vis):
                for b in vis[i + 1:]:
                    assert np.hypot(*(a.kf.x[:2] - b.kf.x[:2])) > 0.3, (seed, e.t)


def test_room_ids_stable_over_long_runs():
    # 20 min of two people wandering. Known limit: when two people meet ~0.6 m apart and
    # both turn back, radar alone can't tell "bounced" from "passed through" (counts as 2).
    total = sum(run("room", 300, seed=s).stats()["id_changes"] for s in range(401, 405))
    assert total <= 2, total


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
