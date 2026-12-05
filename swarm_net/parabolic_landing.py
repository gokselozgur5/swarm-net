"""Ballistic parachute emergency descent and 2-sigma footprint predictor."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Sequence

from swarm_net.models import Vec3


def _require_finite(value: float, name: str) -> None:
    if not math.isfinite(value):
        raise ValueError(f"{name} must be finite")


def _require_bound(value: float, name: str, positive: bool = False) -> None:
    _require_finite(value, name)
    if positive and value <= 0.0:
        raise ValueError(f"{name} must be positive")
    if not positive and value < 0.0:
        raise ValueError(f"{name} must be non-negative")


@dataclass(frozen=True)
class ParachuteConfig:
    """Physical and uncertainty parameters for ballistic parachute recovery."""

    mass_kg: float = 4.5
    canopy_area_m2: float = 2.5
    drag_coefficient: float = 1.35
    air_density_kg_m3: float = 1.225
    opening_delay_s: float = 1.0
    deployment_drag_factor: float = 0.5
    gravity_mps2: float = 9.80665
    wind_sigma_mps: float = 1.5
    position_sigma_m: float = 2.0
    delay_sigma_s: float = 0.25
    sink_sigma_fraction: float = 0.08

    def __post_init__(self) -> None:
        for a in ("mass_kg", "canopy_area_m2", "drag_coefficient", "air_density_kg_m3", "gravity_mps2"):
            _require_bound(getattr(self, a), a, positive=True)
        for a in ("opening_delay_s", "wind_sigma_mps", "position_sigma_m", "delay_sigma_s", "sink_sigma_fraction"):
            _require_bound(getattr(self, a), a, positive=False)
        if not math.isfinite(self.deployment_drag_factor) or not (0.0 <= self.deployment_drag_factor <= 1.0):
            raise ValueError("deployment_drag_factor must be in [0, 1]")



def _validate_vec3(vec: Vec3, name: str) -> None:
    _require_finite(vec.x, f"{name}.x")
    _require_finite(vec.y, f"{name}.y")
    _require_finite(vec.z, f"{name}.z")


@dataclass(frozen=True)
class WindLayer:
    """Horizontal wind velocity across an AGL altitude band in ENU meters."""

    min_alt_agl_m: float
    max_alt_agl_m: float
    wind_x_mps: float
    wind_y_mps: float

    def __post_init__(self) -> None:
        _require_bound(self.min_alt_agl_m, "min_alt_agl_m", positive=False)
        if math.isnan(self.max_alt_agl_m) or self.max_alt_agl_m <= self.min_alt_agl_m:
            raise ValueError("max_alt_agl_m must exceed min_alt_agl_m")
        _require_finite(self.wind_x_mps, "wind_x_mps")
        _require_finite(self.wind_y_mps, "wind_y_mps")


@dataclass(frozen=True)
class ReleaseState:
    """UAV position and velocity in ENU frame when parachute deploys."""

    position: Vec3
    velocity: Vec3
    ground_elevation_m: float = 0.0

    def __post_init__(self) -> None:
        _validate_vec3(self.position, "position")
        _validate_vec3(self.velocity, "velocity")
        _require_finite(self.ground_elevation_m, "ground_elevation_m")
        if self.position.z <= self.ground_elevation_m:
            raise ValueError("release altitude must exceed ground_elevation_m")


@dataclass(frozen=True)
class DescentPrediction:
    """Ballistic opening and canopy-steady vertical descent summary."""

    opening_duration_s: float
    opening_altitude_agl_m: float
    canopy_descent_time_s: float
    total_descent_time_s: float
    terminal_sink_mps: float
    impact_vertical_speed_mps: float
    impact_kinetic_energy_j: float
    deployed_below_ground: bool


def compute_terminal_sink_speed(cfg: ParachuteConfig) -> float:
    """Return steady-state canopy vertical sink speed in m/s."""
    denom = cfg.air_density_kg_m3 * cfg.canopy_area_m2 * cfg.drag_coefficient
    return math.sqrt((2.0 * cfg.mass_kg * cfg.gravity_mps2) / denom)


def compute_descent_profile(release: ReleaseState, cfg: ParachuteConfig = ParachuteConfig()) -> DescentPrediction:
    """Predict ballistic opening transient, canopy descent time, and impact speed."""
    agl = release.position.z - release.ground_elevation_m
    vz0 = release.velocity.z
    g = cfg.gravity_mps2
    terminal_sink = compute_terminal_sink_speed(cfg)
    t_ballistic = (vz0 + math.sqrt(vz0 * vz0 + 2.0 * g * agl)) / g
    if t_ballistic <= cfg.opening_delay_s:
        impact_vz = abs(vz0 - g * t_ballistic)
        ke = 0.5 * cfg.mass_kg * impact_vz * impact_vz
        return DescentPrediction(t_ballistic, 0.0, 0.0, t_ballistic, terminal_sink, impact_vz, ke, True)
    t_open = cfg.opening_delay_s
    h_open = agl + vz0 * t_open - 0.5 * g * t_open * t_open
    canopy_time = h_open / terminal_sink
    ke = 0.5 * cfg.mass_kg * terminal_sink * terminal_sink
    return DescentPrediction(t_open, h_open, canopy_time, t_open + canopy_time, terminal_sink, terminal_sink, ke, False)
