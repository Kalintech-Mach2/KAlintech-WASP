"""Threat assessment from a track's filtered position and velocity.

Closest point of approach (CPA), relative to the sensor at the origin:
    t_cpa = -(p . v) / |v|^2       (clamped to >= 0)
    d_cpa = |p + v * t_cpa|
Closing speed = -(p . v) / |p|      (positive = getting closer)

Score 0-100 blends three things, each 0..1:
    proximity  - how close it already is
    closing    - how fast it is coming in
    collision  - will it pass inside the protected zone soon?
Anything already inside the protected zone is at least 85 (HIGH).
"""
from dataclasses import dataclass
import math


@dataclass
class ThreatConfig:
    zone_radius: float = 1.2       # m, protected zone around the sensor
    max_range: float = 6.0
    v_ref: float = 1.5             # closing speed that counts as "fully fast", m/s
    horizon: float = 5.0           # s, how far ahead CPA matters
    w_prox: float = 0.35
    w_close: float = 0.25
    w_cpa: float = 0.40
    high: float = 70.0
    medium: float = 40.0
    hysteresis: float = 8.0       # score must drop this far below a threshold to downgrade


def clip01(v):
    return max(0.0, min(1.0, v))


def speed_class(speed, cfg):
    s = speed / cfg.v_ref
    if s < 0.15:
        return "stationary"
    if s < 1.0:
        return "slow mover"
    if s < 2.5:
        return "fast mover"
    return "very fast mover"


def assess(x, y, vx, vy, cfg: ThreatConfig):
    r = math.hypot(x, y)
    speed = math.hypot(vx, vy)
    pdotv = x * vx + y * vy
    closing = -pdotv / max(r, 1e-9)
    if speed > 1e-6:
        t_cpa = max(0.0, -pdotv / speed ** 2)
    else:
        t_cpa = 0.0
    d_cpa = math.hypot(x + vx * t_cpa, y + vy * t_cpa)

    prox = clip01(1.0 - (r - cfg.zone_radius) / max(cfg.max_range - cfg.zone_radius, 1e-6))
    close = clip01(closing / cfg.v_ref)
    collision = 0.0
    if closing > 0.05 and t_cpa <= cfg.horizon:
        miss = clip01(1.0 - (d_cpa - cfg.zone_radius) / cfg.zone_radius)   # 1 inside zone, 0 at 2x zone
        collision = miss * (1.0 - t_cpa / cfg.horizon)
    score = 100.0 * clip01(cfg.w_prox * prox + cfg.w_close * close + cfg.w_cpa * collision)

    reasons = []
    inside = r < cfg.zone_radius
    if inside:
        score = max(score, 85.0)
        reasons.append("inside protected zone")
    if closing > 0.15:
        reasons.append(f"closing at {closing:.1f} m/s")
    elif closing < -0.15:
        reasons.append(f"moving away at {-closing:.1f} m/s")
    if collision > 0.05 and not inside and d_cpa <= 1.5 * cfg.zone_radius:
        reasons.append(f"predicted to pass {d_cpa:.1f} m away in {t_cpa:.1f} s")
    if not reasons:
        reasons.append("no approach detected")

    level = "HIGH" if score >= cfg.high else "MEDIUM" if score >= cfg.medium else "LOW"
    return {
        "score": round(score, 1), "level": level, "range": r,
        "az_deg": math.degrees(math.atan2(x, y)), "speed": speed, "closing": closing,
        "t_cpa": t_cpa, "d_cpa": d_cpa, "inside_zone": inside,
        "speed_class": speed_class(speed, cfg), "reasons": reasons,
    }


ORDER = {"LOW": 0, "MEDIUM": 1, "HIGH": 2}


def hold_level(score, old_level, cfg: ThreatConfig):
    """Level with hysteresis: go up immediately, come down only once clearly below the line.
    Stops a target sitting on a boundary from spamming MEDIUM/LOW alerts."""
    raw = "HIGH" if score >= cfg.high else "MEDIUM" if score >= cfg.medium else "LOW"
    if ORDER[raw] >= ORDER[old_level]:
        return raw
    floor = {"HIGH": cfg.high, "MEDIUM": cfg.medium}[old_level] - cfg.hysteresis
    if score >= floor:
        return old_level
    return "MEDIUM" if old_level == "HIGH" and score >= cfg.medium - cfg.hysteresis else raw
