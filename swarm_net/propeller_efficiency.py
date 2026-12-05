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
