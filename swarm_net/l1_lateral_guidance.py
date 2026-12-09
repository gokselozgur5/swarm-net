"""Park-Deyst-How nonlinear L1 lateral path-following guidance controller."""

from __future__ import annotations

from dataclasses import dataclass
import math

GRAVITY_MPS2 = 9.80665


@dataclass(frozen=True)
class L1GuidanceConfig:
    period_sec: float = 18.0
    damping: float = 0.75
    min_l1_m: float = 15.0
    max_bank_rad: float = math.pi / 4.0


@dataclass(frozen=True)
class L1GuidanceCommand:
    l1_dist_m: float
    eta_rad: float
    lateral_accel_mps2: float
    bank_angle_rad: float


def validate_config(cfg: L1GuidanceConfig) -> None:
    if not math.isfinite(cfg.period_sec) or cfg.period_sec <= 0.0:
        raise ValueError("period_sec must be finite and positive")
    if not math.isfinite(cfg.damping) or cfg.damping <= 0.0:
        raise ValueError("damping must be finite and positive")
    if not math.isfinite(cfg.min_l1_m) or cfg.min_l1_m <= 0.0:
        raise ValueError("min_l1_m must be finite and positive")
    if not math.isfinite(cfg.max_bank_rad) or not (0.0 < cfg.max_bank_rad < math.pi / 2.0):
        raise ValueError("max_bank_rad must be finite and in (0, pi/2)")


def compute_l1_distance(cfg: L1GuidanceConfig, groundspeed_mps: float) -> float:
    validate_config(cfg)
    if not math.isfinite(groundspeed_mps) or groundspeed_mps <= 0.0:
        raise ValueError("groundspeed_mps must be finite and positive")
    return max((cfg.damping * cfg.period_sec / math.pi) * groundspeed_mps, cfg.min_l1_m)


def compute_l1_guidance(
    cfg: L1GuidanceConfig,
    pos: tuple[float, float],
    vel: tuple[float, float],
    wp_a: tuple[float, float],
    wp_b: tuple[float, float],
) -> L1GuidanceCommand:
    for val in (*pos, *vel, *wp_a, *wp_b):
        if not math.isfinite(val):
            raise ValueError("all position, velocity, and waypoint inputs must be finite")
    speed = math.hypot(vel[0], vel[1])
    l1_dist_m = compute_l1_distance(cfg, speed)
    seg_x, seg_y = wp_b[0] - wp_a[0], wp_b[1] - wp_a[1]
    seg_len = math.hypot(seg_x, seg_y)
    if seg_len <= 1e-9:
        raise ValueError("waypoint segment must have non-zero length")
    ux, uy = seg_x / seg_len, seg_y / seg_len
    along = max(0.0, min(seg_len, (pos[0] - wp_a[0]) * ux + (pos[1] - wp_a[1]) * uy))
    proj_x, proj_y = wp_a[0] + along * ux, wp_a[1] + along * uy
    xtrack_sq = (pos[0] - proj_x) ** 2 + (pos[1] - proj_y) ** 2
    ahead = math.sqrt(max(0.0, l1_dist_m * l1_dist_m - xtrack_sq))
    l1_vec_x = (proj_x + ahead * ux) - pos[0]
    l1_vec_y = (proj_y + ahead * uy) - pos[1]
    cross = vel[0] * l1_vec_y - vel[1] * l1_vec_x
    dot = vel[0] * l1_vec_x + vel[1] * l1_vec_y
    eta_rad = max(-math.pi / 2.0, min(math.pi / 2.0, math.atan2(cross, dot)))
    lateral_accel_mps2 = (2.0 * speed * speed / l1_dist_m) * math.sin(eta_rad)
    bank_angle_rad = max(-cfg.max_bank_rad, min(cfg.max_bank_rad, math.atan(lateral_accel_mps2 / GRAVITY_MPS2)))
    return L1GuidanceCommand(
        l1_dist_m=l1_dist_m,
        eta_rad=eta_rad,
        lateral_accel_mps2=lateral_accel_mps2,
        bank_angle_rad=bank_angle_rad,
    )
