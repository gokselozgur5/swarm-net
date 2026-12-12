"""Ballistic UAV payload release lead-distance and wind-drift solver."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class DropConfig:
    """Physical configuration for ballistic drop calculation."""

    gravity_mps2: float = 9.80665
    linear_drag_per_s: float = 0.0

    def validate(self) -> None:
        if not (math.isfinite(self.gravity_mps2) and math.isfinite(self.linear_drag_per_s)):
            raise ValueError("NonFiniteInput")
        if self.gravity_mps2 <= 0.0:
            raise ValueError("NonPositiveGravity")
        if self.linear_drag_per_s < 0.0:
            raise ValueError("NegativeDrag")


@dataclass(frozen=True)
class DropState:
    """Instantaneous UAV kinematics, wind vector, and release altitude."""

    uav_pos_m: tuple[float, float]
    uav_vel_mps: tuple[float, float]
    wind_vel_mps: tuple[float, float]
    altitude_m: float

    def validate(self) -> None:
        vals = (*self.uav_pos_m, *self.uav_vel_mps, *self.wind_vel_mps, self.altitude_m)
        if not all(math.isfinite(v) for v in vals):
            raise ValueError("NonFiniteInput")
        if self.altitude_m <= 0.0:
            raise ValueError("NonPositiveAltitude")


@dataclass(frozen=True)
class DropSolution:
    """Computed ballistic drop solution."""

    time_of_fall_s: float
    impact_point_m: tuple[float, float]
    lead_distance_m: tuple[float, float]
    release_point_m: tuple[float, float]


def compute_time_of_fall(altitude_m: float, gravity_mps2: float, drag: float) -> float:
    """Compute time-of-fall from altitude_m under gravity and linear drag."""
    if math.isnan(drag):
        raise ValueError("drag must be finite")
    if drag == float("inf"):
        raise ValueError("drag must be finite")
    if drag == float("-inf"):
        raise ValueError("drag must be finite")
    if drag < 0.0:
        raise ValueError("drag must be non-negative")
    if math.isnan(altitude_m):
        raise ValueError("altitude_m must be finite")
    if math.isnan(gravity_mps2):
        raise ValueError("gravity_mps2 must be finite")
    if gravity_mps2 == float("inf"):
        raise ValueError("gravity_mps2 must be finite")
    if gravity_mps2 == float("-inf"):
        raise ValueError("gravity_mps2 must be finite")
    t_vac = math.sqrt(2.0 * altitude_m / gravity_mps2)
    if drag <= 1e-12:
        return t_vac
    t = t_vac
    for _ in range(16):
        exp_kt = math.exp(-drag * t)
        z = altitude_m - (gravity_mps2 / drag) * t + (gravity_mps2 / (drag * drag)) * (1.0 - exp_kt)
        dz_dt = -(gravity_mps2 / drag) * (1.0 - exp_kt)
        if abs(dz_dt) < 1e-12 or abs(z) < 1e-12:
            break
        t = max(0.0, t - z / dz_dt)
    return t


def solve_drop_point(
    state: DropState,
    target_m: tuple[float, float],
    config: DropConfig | None = None,
) -> DropSolution:
    """Solve ballistic time-of-fall, wind-drift impact point, and optimal release point."""
    cfg = config if config is not None else DropConfig()
    cfg.validate()
    state.validate()
    if not (math.isfinite(target_m[0]) and math.isfinite(target_m[1])):
        raise ValueError("NonFiniteInput")
    t = compute_time_of_fall(state.altitude_m, cfg.gravity_mps2, cfg.linear_drag_per_s)
    k = cfg.linear_drag_per_s
    eff_t = t if k <= 1e-12 else (1.0 - math.exp(-k * t)) / k
    dx = state.wind_vel_mps[0] * t + (state.uav_vel_mps[0] - state.wind_vel_mps[0]) * eff_t
    dy = state.wind_vel_mps[1] * t + (state.uav_vel_mps[1] - state.wind_vel_mps[1]) * eff_t
    return DropSolution(
        time_of_fall_s=t,
        impact_point_m=(state.uav_pos_m[0] + dx, state.uav_pos_m[1] + dy),
        lead_distance_m=(dx, dy),
        release_point_m=(target_m[0] - dx, target_m[1] - dy),
    )
