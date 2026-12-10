"""ISA density altitude and indicated-to-true airspeed."""

from __future__ import annotations

import math
from dataclasses import dataclass

T0_K = 288.15
P0_PA = 101325.0
LAPSE_K_PER_M = 0.0065
G_MPS2 = 9.80665
R_AIR = 287.05287


def rho0() -> float:
    return P0_PA / (R_AIR * T0_K)


@dataclass
class IsaAirInput:
    """Static pressure, temperature, and indicated airspeed."""

    pressure_pa: float
    temperature_k: float
    indicated_airspeed_mps: float


@dataclass
class IsaAirOutput:
    """Density, density altitude, and true airspeed."""

    density_kg_m3: float
    density_altitude_m: float
    true_airspeed_mps: float


def isa_air(inp: IsaAirInput) -> IsaAirOutput:
    if not math.isfinite(inp.pressure_pa) or inp.pressure_pa <= 0.0:
        raise ValueError("pressure_pa must be finite and > 0")
    if not math.isfinite(inp.temperature_k) or inp.temperature_k <= 0.0:
        raise ValueError("temperature_k must be finite and > 0")
    if (
        not math.isfinite(inp.indicated_airspeed_mps)
        or inp.indicated_airspeed_mps < 0.0
    ):
        raise ValueError("indicated_airspeed_mps must be finite and >= 0")
    density = inp.pressure_pa / (R_AIR * inp.temperature_k)
    density_altitude_m = (T0_K / LAPSE_K_PER_M) * (
        1.0 - (density / rho0()) ** ((LAPSE_K_PER_M * R_AIR) / G_MPS2)
    )
    true_airspeed_mps = inp.indicated_airspeed_mps * math.sqrt(rho0() / density)
    return IsaAirOutput(
        density_kg_m3=density,
        density_altitude_m=density_altitude_m,
        true_airspeed_mps=true_airspeed_mps,
    )
