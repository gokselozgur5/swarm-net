"""Pitot-static airspeed calibration and IAS/CAS/TAS conversion utilities."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Sequence

ISA_SEA_LEVEL_DENSITY_KG_M3 = 1.225
ISA_SEA_LEVEL_PRESSURE_PA = 101325.0
ISA_SEA_LEVEL_TEMP_K = 288.15
ISA_LAPSE_RATE_K_PER_M = 0.0065
AIR_GAS_CONSTANT = 287.05287
GRAVITY = 9.80665
GAMMA_AIR = 1.4
TROPOPAUSE_ALTITUDE_M = 11000.0
MAX_ISA_ALTITUDE_M = 20000.0
ISA_SPEED_OF_SOUND_MPS = math.sqrt(GAMMA_AIR * AIR_GAS_CONSTANT * ISA_SEA_LEVEL_TEMP_K)


def _require_finite(value: float, name: str) -> float:
    if not math.isfinite(value):
        raise ValueError(f"{name} must be finite")
    return float(value)


def _require_positive(value: float, name: str) -> float:
    val = _require_finite(value, name)
    if val <= 0.0:
        raise ValueError(f"{name} must be positive")
    return val
