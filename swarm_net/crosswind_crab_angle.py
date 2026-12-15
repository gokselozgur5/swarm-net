"""Crosswind crab-angle heading and ground-speed course compensator."""

from dataclasses import dataclass
import math

from .angle_wrap_math import wrap_pi


@dataclass(frozen=True)
class CrabAngleResult:
    heading_rad: float
    crab_angle_rad: float
    ground_speed_mps: float
    clamped: bool


def compute_crab_angle(
    desired_course_rad: float,
    airspeed_mps: float,
    wind_speed_mps: float,
    wind_dir_rad: float,
) -> CrabAngleResult:
    """Compute heading, crab angle, and ground speed for a desired course under wind."""
    for val in (desired_course_rad, airspeed_mps, wind_speed_mps, wind_dir_rad):
        if not math.isfinite(val):
            raise ValueError("inputs must be finite")
    if airspeed_mps <= 0.0 or wind_speed_mps < 0.0:
        raise ValueError("airspeed must be positive and wind speed non-negative")

    rel_wind = wind_dir_rad - desired_course_rad
    v_cross = wind_speed_mps * math.sin(rel_wind)
    v_tail = wind_speed_mps * math.cos(rel_wind)
    raw_sin = -v_cross / airspeed_mps
    clamped = abs(raw_sin) > 1.0
    sin_crab = max(-1.0, min(1.0, raw_sin))
    crab_angle_rad = math.asin(sin_crab)
    if crab_angle_rad == 0.0 and -math.pi < desired_course_rad < math.pi:
        heading_rad = desired_course_rad
    else:
        heading_rad = wrap_pi(desired_course_rad + crab_angle_rad)
    ground_speed_mps = max(0.0, airspeed_mps * math.cos(crab_angle_rad) + v_tail)
    return CrabAngleResult(
        heading_rad=heading_rad,
        crab_angle_rad=crab_angle_rad,
        ground_speed_mps=ground_speed_mps,
        clamped=clamped,
    )
