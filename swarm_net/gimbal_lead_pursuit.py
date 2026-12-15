"""3D moving-target optical gimbal lead-pursuit tracker."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class GimbalLeadConfig:
    lead_time_s: float = 0.1
    max_rate_rad_s: float = 3.0
    min_range_m: float = 1e-3


@dataclass(frozen=True)
class TargetState3d:
    pos_m: tuple[float, float, float]
    vel_mps: tuple[float, float, float]


@dataclass(frozen=True)
class GimbalCommand:
    azimuth_rad: float
    elevation_rad: float
    azimuth_rate_rad_s: float
    elevation_rate_rad_s: float
    slant_range_m: float


def compute_gimbal_lead_pursuit(
    target: TargetState3d, cfg: GimbalLeadConfig = GimbalLeadConfig()
) -> GimbalCommand:
    if (
        not (math.isfinite(cfg.lead_time_s) and math.isfinite(cfg.max_rate_rad_s) and math.isfinite(cfg.min_range_m))
        or cfg.lead_time_s < 0.0
        or cfg.max_rate_rad_s <= 0.0
        or cfg.min_range_m <= 0.0
    ):
        raise ValueError("invalid gimbal lead config")
    if any(not math.isfinite(v) for v in (*target.pos_m, *target.vel_mps)):
        raise ValueError("non-finite target state")
    px = target.pos_m[0] + target.vel_mps[0] * cfg.lead_time_s
    py = target.pos_m[1] + target.vel_mps[1] * cfg.lead_time_s
    pz = target.pos_m[2] + target.vel_mps[2] * cfg.lead_time_s
    r_xy = math.hypot(px, py)
    r = math.hypot(r_xy, pz)
    if r < cfg.min_range_m:
        raise ValueError("target range below minimum")
    vx, vy, vz = target.vel_mps
    if 0.0 < r_xy < cfg.min_range_m:
        raise ValueError("horizontal range must reach the minimum")
    if r_xy >= cfg.min_range_m:
        az_r = max(-cfg.max_rate_rad_s, min(cfg.max_rate_rad_s, (px * vy - py * vx) / (r_xy * r_xy)))
        el_r = max(-cfg.max_rate_rad_s, min(cfg.max_rate_rad_s, (r_xy * vz - pz * (px * vx + py * vy) / r_xy) / (r * r)))
    else:
        az_r, el_r = 0.0, 0.0
    return GimbalCommand(math.atan2(py, px), math.atan2(pz, r_xy), az_r, el_r, r)
