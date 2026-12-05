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


@dataclass(frozen=True)
class PitotCalParams:
    """Pitot-static sensor calibration parameters."""

    scale_factor: float = 1.0
    zero_offset_pa: float = 0.0
    position_scale: float = 1.0
    position_offset_mps: float = 0.0
    min_dp_pa: float = 0.0

    def __post_init__(self) -> None:
        _require_positive(self.scale_factor, "scale_factor")
        _require_finite(self.zero_offset_pa, "zero_offset_pa")
        _require_positive(self.position_scale, "position_scale")
        _require_finite(self.position_offset_mps, "position_offset_mps")
        _require_finite(self.min_dp_pa, "min_dp_pa")
        if self.min_dp_pa < 0.0:
            raise ValueError("min_dp_pa must be non-negative")

    def apply_dp(self, raw_dp_pa: float) -> float:
        """Apply zero-offset removal, scale correction, and deadband clamp."""
        raw = _require_finite(raw_dp_pa, "raw_dp_pa")
        dp = (raw - self.zero_offset_pa) * self.scale_factor
        return 0.0 if dp <= self.min_dp_pa else dp


@dataclass(frozen=True)
class AirspeedSample:
    """Converted airspeed sample across IAS, CAS, EAS, and TAS."""

    ias_mps: float
    cas_mps: float
    tas_mps: float
    eas_mps: float
    mach: float
    calibrated_dp_pa: float
    air_density_kg_m3: float


@dataclass(frozen=True)
class PitotCalEstimate:
    """Result of pitot-static scale-factor and zero-offset estimation."""

    params: PitotCalParams
    sample_count: int
    rmse_dp_pa: float
    rmse_tas_mps: float
    r_squared: float
