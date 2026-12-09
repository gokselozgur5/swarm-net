"""Non-standard ISA temperature-lapse-rate hypsometric barometric altitude converter."""

from dataclasses import dataclass
import math

G0 = 9.80665
R_AIR = 287.05287
EPS_LAPSE = 1e-12


@dataclass(frozen=True)
class BaroTempLapseConfig:
    """Configuration for non-standard hypsometric pressure-to-MSL altitude conversion."""

    ref_pressure_pa: float = 101_325.0
    ref_temp_k: float = 288.15
    lapse_rate_k_per_m: float = 0.0065


def pressure_to_msl_m(
    pressure_pa: float,
    cfg: BaroTempLapseConfig = BaroTempLapseConfig(),
) -> float:
    """Convert static barometric pressure (Pa) to MSL altitude (m)."""
    vals = (pressure_pa, cfg.ref_pressure_pa, cfg.ref_temp_k, cfg.lapse_rate_k_per_m)
    if any(not math.isfinite(v) for v in vals):
        raise ValueError("All barometric inputs must be finite.")
    if pressure_pa <= 0.0 or cfg.ref_pressure_pa <= 0.0:
        raise ValueError("Pressures must be strictly positive.")
    if cfg.ref_temp_k <= 0.0:
        raise ValueError("Reference temperature must be strictly positive.")

    ratio = pressure_pa / cfg.ref_pressure_pa
    if abs(cfg.lapse_rate_k_per_m) < EPS_LAPSE:
        return (R_AIR * cfg.ref_temp_k / G0) * math.log(1.0 / ratio)

    exp = (R_AIR * cfg.lapse_rate_k_per_m) / G0
    return (cfg.ref_temp_k / cfg.lapse_rate_k_per_m) * (1.0 - ratio**exp)
