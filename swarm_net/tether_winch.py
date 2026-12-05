"""Tethered drone and UGV winch tension, wind sag, and flight envelope checks."""

from __future__ import annotations

from dataclasses import dataclass
import math

from .models import Vec3


@dataclass(frozen=True)
class WinchConfig:
    """Physical limits and cable properties for a tethered drone winch."""

    max_tether_length_m: float = 120.0
    min_tension_n: float = 4.0
    max_tension_n: float = 180.0
    linear_mass_kg_per_m: float = 0.035
    drag_coeff: float = 1.1
    cable_diameter_m: float = 0.004
    air_density_kg_m3: float = 1.225
    min_ground_clearance_m: float = 1.5
    min_elevation_deg: float = 15.0
    gravity_mps2: float = 9.80665


@dataclass(frozen=True)
class TetherState:
    """Instantaneous UGV anchor, drone position, paid-out cable, and wind."""

    anchor: Vec3
    drone_pos: Vec3
    paid_out_length_m: float
    wind_mps: Vec3 = Vec3(0.0, 0.0, 0.0)


@dataclass(frozen=True)
class CatenaryEstimate:
    """Computed tether geometry, wind-induced sag, clearance, and tension."""

    chord_length_m: float
    horizontal_span_m: float
    altitude_agl_m: float
    elevation_deg: float
    slack_m: float
    lateral_wind_force_n: float
    tether_weight_n: float
    catenary_sag_m: float
    min_cable_clearance_m: float
    estimated_tension_n: float


def validate_winch_config(cfg: WinchConfig) -> None:
    """Validate winch limits and physical tether constants."""
    if cfg.max_tether_length_m <= 0.0:
        raise ValueError("max_tether_length_m must be positive")
    if cfg.min_tension_n <= 0.0 or cfg.max_tension_n <= cfg.min_tension_n:
        raise ValueError("tension bounds must satisfy 0 < min_tension_n < max_tension_n")
    if cfg.linear_mass_kg_per_m <= 0.0 or cfg.cable_diameter_m <= 0.0:
        raise ValueError("linear_mass_kg_per_m and cable_diameter_m must be positive")
    if cfg.air_density_kg_m3 < 0.0 or cfg.drag_coeff < 0.0 or cfg.gravity_mps2 <= 0.0:
        raise ValueError("air_density, drag_coeff must be non-negative and gravity positive")
    if cfg.min_ground_clearance_m < 0.0 or not (0.0 <= cfg.min_elevation_deg <= 90.0):
        raise ValueError("invalid ground clearance or elevation angle limit")


def compute_wind_drag_n(
    paid_out_length_m: float,
    anchor: Vec3,
    drone_pos: Vec3,
    wind_mps: Vec3,
    cfg: WinchConfig = WinchConfig(),
) -> float:
    """Compute cross-wind aerodynamic drag force (N) integrated along the tether."""
    validate_winch_config(cfg)
    if paid_out_length_m <= 0.0:
        return 0.0
    dx, dy, dz = drone_pos.x - anchor.x, drone_pos.y - anchor.y, drone_pos.z - anchor.z
    chord = math.sqrt(dx * dx + dy * dy + dz * dz)
    wind_sq = wind_mps.x ** 2 + wind_mps.y ** 2 + wind_mps.z ** 2
    if chord <= 1e-9:
        v_perp_sq = wind_sq
    else:
        ux, uy, uz = dx / chord, dy / chord, dz / chord
        v_along = wind_mps.x * ux + wind_mps.y * uy + wind_mps.z * uz
        v_perp_sq = max(0.0, wind_sq - v_along * v_along)
    area_m2 = cfg.cable_diameter_m * paid_out_length_m
    return 0.5 * cfg.air_density_kg_m3 * v_perp_sq * cfg.drag_coeff * area_m2
