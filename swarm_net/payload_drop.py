"""Ballistic wind-compensated payload release calculator."""

from __future__ import annotations

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class ReleasePlan:
    """Computed release coordinates and ballistic flight metrics."""

    release_x: float
    release_y: float
    flight_time_s: float
    wind_drift_x: float
    wind_drift_y: float


def compute_flight_time(
    altitude_m: float,
    vertical_vel_mps: float = 0.0,
    gravity_mps2: float = 9.80665,
) -> float:
    """Return time to ground in seconds for a downward-positive vertical velocity."""
    if not (math.isfinite(altitude_m) and math.isfinite(vertical_vel_mps) and math.isfinite(gravity_mps2)):
        raise ValueError("flight time inputs must be finite")
    if altitude_m <= 0.0:
        raise ValueError("altitude_m must be positive")
    if gravity_mps2 <= 0.0:
        raise ValueError("gravity_mps2 must be positive")
    discriminant = vertical_vel_mps**2 + 2.0 * gravity_mps2 * altitude_m
    return (-vertical_vel_mps + math.sqrt(discriminant)) / gravity_mps2


def compute_release_point(
    target_xy: tuple[float, float],
    drone_vel_xy: tuple[float, float],
    wind_vel_xy: tuple[float, float],
    altitude_m: float,
    drag_factor: float = 0.15,
) -> ReleasePlan:
    """Compute wind-compensated release coordinates for a target."""
    if not all(math.isfinite(v) for v in (*target_xy, *drone_vel_xy, *wind_vel_xy)):
        raise ValueError("coordinate and velocity inputs must be finite")
    if not 0.0 <= drag_factor <= 1.0:
        raise ValueError("drag_factor must be between 0.0 and 1.0")
    flight_time = compute_flight_time(altitude_m)
    drift_x = wind_vel_xy[0] * flight_time * drag_factor
    drift_y = wind_vel_xy[1] * flight_time * drag_factor
    release_x = target_xy[0] - drone_vel_xy[0] * flight_time - drift_x
    release_y = target_xy[1] - drone_vel_xy[1] * flight_time - drift_y
    return ReleasePlan(release_x, release_y, flight_time, drift_x, drift_y)
