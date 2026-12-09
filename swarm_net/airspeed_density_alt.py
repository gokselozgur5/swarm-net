"""ISA air density, density altitude, and IAS-to-TAS converter."""

from __future__ import annotations

from dataclasses import dataclass
import math

ISA_SEA_LEVEL_PRESSURE_PA = 101_325.0
ISA_SEA_LEVEL_TEMP_K = 288.15
ISA_LAPSE_RATE_K_PER_M = 0.0065
ISA_RHO0_KG_M3 = 1.225
R_AIR_J_PER_KG_K = 287.05
GRAVITY_MPS2 = 9.80665


@dataclass(frozen=True)
class AirDataSample:
    static_pressure_pa: float
    oat_kelvin: float
    ias_mps: float


@dataclass(frozen=True)
class AirDataResult:
    air_density_kg_m3: float
    density_altitude_m: float
    tas_mps: float


def validate_air_data(sample: AirDataSample) -> None:
    if not math.isfinite(sample.static_pressure_pa) or sample.static_pressure_pa <= 0.0:
        raise ValueError("static_pressure_pa must be finite and positive")
    if not math.isfinite(sample.oat_kelvin) or sample.oat_kelvin <= 0.0:
        raise ValueError("oat_kelvin must be finite and positive")
    if not math.isfinite(sample.ias_mps) or sample.ias_mps < 0.0:
        raise ValueError("ias_mps must be finite and non-negative")


def compute_air_density_kg_m3(static_pressure_pa: float, oat_kelvin: float) -> float:
    return static_pressure_pa / (R_AIR_J_PER_KG_K * oat_kelvin)


def compute_density_altitude_m(air_density_kg_m3: float) -> float:
    exponent = (R_AIR_J_PER_KG_K * ISA_LAPSE_RATE_K_PER_M) / (
        GRAVITY_MPS2 - R_AIR_J_PER_KG_K * ISA_LAPSE_RATE_K_PER_M
    )
    ratio = air_density_kg_m3 / ISA_RHO0_KG_M3
    return (ISA_SEA_LEVEL_TEMP_K / ISA_LAPSE_RATE_K_PER_M) * (1.0 - ratio**exponent)


def ias_to_tas_mps(ias_mps: float, air_density_kg_m3: float) -> float:
    return ias_mps * math.sqrt(ISA_RHO0_KG_M3 / air_density_kg_m3)


def evaluate_air_data(sample: AirDataSample) -> AirDataResult:
    validate_air_data(sample)
    rho = compute_air_density_kg_m3(sample.static_pressure_pa, sample.oat_kelvin)
    da_m = compute_density_altitude_m(rho)
    tas = ias_to_tas_mps(sample.ias_mps, rho)
    return AirDataResult(air_density_kg_m3=rho, density_altitude_m=da_m, tas_mps=tas)
