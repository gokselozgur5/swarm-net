"""Altitude density-corrected propeller thrust, power, and endurance estimator."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Optional

GRAVITY = 9.80665
ISA_SEA_LEVEL_PRESSURE_PA = 101325.0
ISA_SEA_LEVEL_TEMP_K = 288.15
ISA_SEA_LEVEL_DENSITY = 1.225
ISA_LAPSE_RATE_K_PER_M = 0.0065
AIR_GAS_CONSTANT = 287.05287
TROPOPAUSE_ALTITUDE_M = 11000.0
MAX_ISA_ALTITUDE_M = 20000.0


def _require_finite(value: float, name: str) -> None:
    if not math.isfinite(value):
        raise ValueError(f"{name} must be finite")


def isa_air_density(altitude_m: float, temp_offset_c: float = 0.0) -> float:
    """Compute ISA air density (kg/m^3) with optional temperature offset (K/C)."""
    _require_finite(altitude_m, "altitude_m")
    _require_finite(temp_offset_c, "temp_offset_c")
    if altitude_m < -500.0 or altitude_m > MAX_ISA_ALTITUDE_M:
        raise ValueError(f"altitude_m must be in [-500, {MAX_ISA_ALTITUDE_M}]")
    exponent = GRAVITY / (AIR_GAS_CONSTANT * ISA_LAPSE_RATE_K_PER_M)
    if altitude_m <= TROPOPAUSE_ALTITUDE_M:
        temp_isa = ISA_SEA_LEVEL_TEMP_K - ISA_LAPSE_RATE_K_PER_M * altitude_m
        pressure = ISA_SEA_LEVEL_PRESSURE_PA * (temp_isa / ISA_SEA_LEVEL_TEMP_K) ** exponent
    else:
        t_trop = ISA_SEA_LEVEL_TEMP_K - ISA_LAPSE_RATE_K_PER_M * TROPOPAUSE_ALTITUDE_M
        p_trop = ISA_SEA_LEVEL_PRESSURE_PA * (t_trop / ISA_SEA_LEVEL_TEMP_K) ** exponent
        dh = altitude_m - TROPOPAUSE_ALTITUDE_M
        pressure = p_trop * math.exp(-GRAVITY * dh / (AIR_GAS_CONSTANT * t_trop))
        temp_isa = t_trop
    temp_actual = temp_isa + temp_offset_c
    if temp_actual <= 50.0:
        raise ValueError("resulting ambient temperature must exceed 50 K")
    return pressure / (AIR_GAS_CONSTANT * temp_actual)


def density_ratio(altitude_m: float, temp_offset_c: float = 0.0) -> float:
    """Return dimensionless air density ratio sigma = rho / rho_0."""
    return isa_air_density(altitude_m, temp_offset_c) / ISA_SEA_LEVEL_DENSITY


@dataclass(frozen=True)
class PropulsionConfig:
    """Airframe, rotor, and battery configuration for propulsion analysis."""

    mass_kg: float
    rotor_count: int = 4
    rotor_diameter_m: float = 0.38
    sea_level_max_thrust_n: float = 36.0
    figure_of_merit: float = 0.72
    prop_efficiency: float = 0.75
    drivetrain_efficiency: float = 0.85
    parasitic_drag_area_m2: float = 0.06
    battery_energy_wh: float = 220.0
    usable_battery_fraction: float = 0.85
    avionics_power_w: float = 18.0
    min_thrust_to_weight: float = 1.3

    def __post_init__(self) -> None:
        if self.rotor_count < 1:
            raise ValueError("rotor_count must be >= 1")
        for name in ("mass_kg", "rotor_diameter_m", "sea_level_max_thrust_n", "battery_energy_wh"):
            val = getattr(self, name)
            _require_finite(val, name)
            if val <= 0.0:
                raise ValueError(f"{name} must be positive")
        for name in ("figure_of_merit", "prop_efficiency", "drivetrain_efficiency", "usable_battery_fraction"):
            val = getattr(self, name)
            _require_finite(val, name)
            if not (0.0 < val <= 1.0):
                raise ValueError(f"{name} must be in (0, 1]")
        for name in ("parasitic_drag_area_m2", "avionics_power_w"):
            val = getattr(self, name)
            _require_finite(val, name)
            if val < 0.0:
                raise ValueError(f"{name} must be non-negative")
        _require_finite(self.min_thrust_to_weight, "min_thrust_to_weight")
        if self.min_thrust_to_weight < 1.0:
            raise ValueError("min_thrust_to_weight must be >= 1.0")

    @property
    def total_disk_area_m2(self) -> float:
        """Return combined swept disk area (m^2) across all rotors."""
        return self.rotor_count * math.pi * (0.5 * self.rotor_diameter_m) ** 2
