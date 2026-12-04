"""Barometric altitude estimation and QNH/temperature-compensated variometer."""

from dataclasses import dataclass

ISA_SEA_LEVEL_HPA = 1013.25
ISA_TEMP_KELVIN = 288.15
LAPSE_RATE_K_PER_M = 0.0065
HYPSOMETRIC_EXPONENT = 0.1902632365084836


@dataclass(frozen=True)
class BaroConfig:
    """Configuration for barometric altitude and variometer filtering."""

    qnh_hpa: float = ISA_SEA_LEVEL_HPA
    vario_alpha: float = 0.25


@dataclass(frozen=True)
class BaroReading:
    """Processed barometric altitude and vertical speed sample."""

    altitude_m: float
    vertical_speed_mps: float
    pressure_hpa: float
    temp_c: float


def pressure_to_altitude(
    pressure_hpa: float,
    qnh_hpa: float = ISA_SEA_LEVEL_HPA,
    temp_c: float = 15.0,
) -> float:
    """Convert static pressure (hPa) to QNH and temperature-compensated altitude (m)."""
    if pressure_hpa <= 0.0 or qnh_hpa <= 0.0:
        raise ValueError("Pressure and QNH must be positive")
    temp_k = temp_c + 273.15
    if temp_k <= 0.0:
        raise ValueError("Temperature must be above absolute zero")
    ratio = pressure_hpa / qnh_hpa
    return (temp_k / LAPSE_RATE_K_PER_M) * (1.0 - ratio**HYPSOMETRIC_EXPONENT)
