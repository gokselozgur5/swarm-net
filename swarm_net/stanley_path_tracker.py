"""Nonlinear Stanley cross-track and heading-error steering controller."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class StanleyConfig:
    """Configuration for the Stanley path tracker."""

    cross_track_gain: float = 1.5
    softening_speed: float = 0.5
    curvature_gain: float = 0.0
    max_steer_rad: float = math.pi / 4.0


def validate_stanley_config(cfg: StanleyConfig) -> None:
    """Validate Stanley configuration parameters."""
    vals = (cfg.cross_track_gain, cfg.softening_speed, cfg.curvature_gain, cfg.max_steer_rad)
    if not all(math.isfinite(v) for v in vals):
        raise ValueError("StanleyConfig parameters must be finite")
    if cfg.cross_track_gain <= 0.0 or cfg.softening_speed <= 0.0 or cfg.curvature_gain < 0.0:
        raise ValueError("StanleyConfig gains must be positive (curvature_gain >= 0)")
    if cfg.max_steer_rad <= 0.0 or cfg.max_steer_rad > math.pi:
        raise ValueError("max_steer_rad must be in (0, pi]")


def wrap_angle_rad(angle_rad: float) -> float:
    """Wrap an angle in radians to [-pi, pi]."""
    if not math.isfinite(angle_rad):
        raise ValueError("angle_rad must be finite")
    if -math.pi <= angle_rad <= math.pi:
        return angle_rad
    wrapped = (angle_rad + math.pi) % (2.0 * math.pi) - math.pi
    if wrapped == -math.pi and angle_rad > 0.0:
        return math.pi
    return wrapped


def compute_stanley_steer(
    cfg: StanleyConfig,
    heading_error_rad: float,
    cross_track_error_m: float,
    speed_mps: float,
    path_curvature_rad_per_m: float = 0.0,
) -> float:
    """Compute clamped Stanley steering angle in radians."""
    validate_stanley_config(cfg)
    inputs = (heading_error_rad, cross_track_error_m, speed_mps, path_curvature_rad_per_m)
    if not all(math.isfinite(v) for v in inputs):
        raise ValueError("Stanley inputs must be finite")
    psi = wrap_angle_rad(heading_error_rad)
    denom = abs(speed_mps) + cfg.softening_speed
    crosstrack_term = math.atan2(cfg.cross_track_gain * cross_track_error_m, denom)
    raw = psi + crosstrack_term + cfg.curvature_gain * path_curvature_rad_per_m
    return max(-cfg.max_steer_rad, min(cfg.max_steer_rad, raw))
