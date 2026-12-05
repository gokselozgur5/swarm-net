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


def air_density_from_pressure_temp(
    static_pressure_pa: float,
    temp_c: float = 15.0,
) -> float:
    """Compute dry air density (kg/m^3) from static pressure and temperature."""
    pressure = _require_positive(static_pressure_pa, "static_pressure_pa")
    temp_k = _require_positive(_require_finite(temp_c, "temp_c") + 273.15, "temp_k")
    return pressure / (AIR_GAS_CONSTANT * temp_k)


def speed_of_sound(temp_c: float = 15.0) -> float:
    """Compute local speed of sound (m/s) in dry air at temp_c."""
    temp_k = _require_positive(_require_finite(temp_c, "temp_c") + 273.15, "temp_k")
    return math.sqrt(GAMMA_AIR * AIR_GAS_CONSTANT * temp_k)


def isa_pressure_temp(altitude_m: float, temp_offset_c: float = 0.0) -> tuple[float, float]:
    """Return ISA static pressure (Pa) and ambient temperature (C) at altitude_m."""
    alt = _require_finite(altitude_m, "altitude_m")
    offset = _require_finite(temp_offset_c, "temp_offset_c")
    if alt < -500.0 or alt > MAX_ISA_ALTITUDE_M:
        raise ValueError(f"altitude_m must be in [-500, {MAX_ISA_ALTITUDE_M}]")
    exp = GRAVITY / (AIR_GAS_CONSTANT * ISA_LAPSE_RATE_K_PER_M)
    if alt <= TROPOPAUSE_ALTITUDE_M:
        temp_isa = ISA_SEA_LEVEL_TEMP_K - ISA_LAPSE_RATE_K_PER_M * alt
        pressure = ISA_SEA_LEVEL_PRESSURE_PA * (temp_isa / ISA_SEA_LEVEL_TEMP_K) ** exp
    else:
        t_trop = ISA_SEA_LEVEL_TEMP_K - ISA_LAPSE_RATE_K_PER_M * TROPOPAUSE_ALTITUDE_M
        p_trop = ISA_SEA_LEVEL_PRESSURE_PA * (t_trop / ISA_SEA_LEVEL_TEMP_K) ** exp
        pressure = p_trop * math.exp(-GRAVITY * (alt - TROPOPAUSE_ALTITUDE_M) / (AIR_GAS_CONSTANT * t_trop))
        temp_isa = t_trop
    return pressure, (temp_isa + offset) - 273.15


def dp_to_ias(dp_pa: float, sea_level_density: float = ISA_SEA_LEVEL_DENSITY_KG_M3) -> float:
    """Convert differential pressure (Pa) to indicated airspeed (m/s)."""
    dp = _require_finite(dp_pa, "dp_pa")
    rho0 = _require_positive(sea_level_density, "sea_level_density")
    return 0.0 if dp <= 0.0 else math.sqrt(2.0 * dp / rho0)


def ias_to_dp(ias_mps: float, sea_level_density: float = ISA_SEA_LEVEL_DENSITY_KG_M3) -> float:
    """Convert indicated airspeed (m/s) to incompressible dynamic pressure (Pa)."""
    ias = _require_finite(ias_mps, "ias_mps")
    rho0 = _require_positive(sea_level_density, "sea_level_density")
    if ias < 0.0:
        raise ValueError("ias_mps must be non-negative")
    return 0.5 * rho0 * ias * ias


def dp_to_cas(dp_pa: float) -> float:
    """Convert pitot impact pressure (Pa) to calibrated airspeed (m/s) via Saint-Venant."""
    dp = _require_finite(dp_pa, "dp_pa")
    if dp <= 0.0:
        return 0.0
    exp = (GAMMA_AIR - 1.0) / GAMMA_AIR
    term = (dp / ISA_SEA_LEVEL_PRESSURE_PA + 1.0) ** exp - 1.0
    return ISA_SPEED_OF_SOUND_MPS * math.sqrt((2.0 / (GAMMA_AIR - 1.0)) * term)


def cas_to_dp(cas_mps: float) -> float:
    """Convert calibrated airspeed (m/s) to pitot impact pressure (Pa)."""
    cas = _require_finite(cas_mps, "cas_mps")
    if cas < 0.0:
        raise ValueError("cas_mps must be non-negative")
    mach_sl = cas / ISA_SPEED_OF_SOUND_MPS
    exp = GAMMA_AIR / (GAMMA_AIR - 1.0)
    return ISA_SEA_LEVEL_PRESSURE_PA * ((1.0 + 0.5 * (GAMMA_AIR - 1.0) * mach_sl * mach_sl) ** exp - 1.0)
