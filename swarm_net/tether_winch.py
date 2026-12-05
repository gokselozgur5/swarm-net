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
