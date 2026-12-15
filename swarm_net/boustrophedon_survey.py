"""Rotated rectangular ROI boustrophedon aerial survey waypoint generator."""

from dataclasses import dataclass
import math
from typing import List


@dataclass(frozen=True)
class SurveyWaypoint:
    x: float
    y: float


@dataclass(frozen=True)
class SurveyPlan:
    waypoints: List[SurveyWaypoint]
    lane_count: int
    total_distance_m: float


def _validate(
    vals: tuple[float, ...], width_m: float, height_m: float, lane_spacing_m: float, overshoot_m: float
) -> None:
    if any(not math.isfinite(v) for v in vals):
        raise ValueError("survey parameters must be finite")
    if width_m <= 0.0 or height_m <= 0.0 or lane_spacing_m <= 0.0:
        raise ValueError("width_m, height_m, and lane_spacing_m must be positive")
    if overshoot_m < 0.0:
        raise ValueError("overshoot_m must be non-negative")


def generate_survey(
    center_x: float,
    center_y: float,
    width_m: float,
    height_m: float,
    lane_spacing_m: float,
    heading_rad: float = 0.0,
    overshoot_m: float = 0.0,
) -> SurveyPlan:
    """Generate alternating-lane lawnmower waypoints for a rotated rectangular ROI."""
    _validate((center_x, center_y, width_m, height_m, lane_spacing_m, heading_rad, overshoot_m), width_m, height_m, lane_spacing_m, overshoot_m)
    half_w = width_m * 0.5 + overshoot_m
    half_h = height_m * 0.5
    ratio = height_m / lane_spacing_m
    whole = math.floor(ratio)
    if whole < ratio <= whole + 1e-9:
        ratio = math.nextafter(float(whole), 0.0)
    lane_count = math.floor(ratio) + 1
    cos_h, sin_h = math.cos(heading_rad), math.sin(heading_rad)
    waypoints: List[SurveyWaypoint] = []
    for i in range(lane_count):
        ly = min(-half_h + i * lane_spacing_m, half_h)
        xs = (-half_w, half_w) if i % 2 == 0 else (half_w, -half_w)
        for lx in xs:
            waypoints.append(SurveyWaypoint(center_x + lx * cos_h - ly * sin_h, center_y + lx * sin_h + ly * cos_h))
    total_distance_m = sum(math.hypot(b.x - a.x, b.y - a.y) for a, b in zip(waypoints, waypoints[1:]))
    return SurveyPlan(waypoints=waypoints, lane_count=lane_count, total_distance_m=total_distance_m)
