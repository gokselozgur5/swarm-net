"""Clear-sky solar irradiance and UAV wing power harvest estimator."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class SolarConfig:
    wing_area_m2: float = 1.2
    panel_efficiency: float = 0.22
    panel_tilt_deg: float = 0.0
    solar_constant_wm2: float = 1361.0


@dataclass(frozen=True)
class SolarEstimate:
    air_mass: float
    dni_wm2: float
    incidence_cosine: float
    harvest_power_w: float


def _validate_config(cfg: SolarConfig) -> None:
    vals = (cfg.wing_area_m2, cfg.panel_efficiency, cfg.panel_tilt_deg, cfg.solar_constant_wm2)
    if not all(math.isfinite(v) for v in vals):
        raise ValueError("non-finite solar config input")
    if cfg.wing_area_m2 <= 0.0 or cfg.solar_constant_wm2 < 0.0:
        raise ValueError("invalid wing area or solar constant")
    if not (0.0 <= cfg.panel_efficiency <= 1.0):
        raise ValueError("panel_efficiency must be in [0.0, 1.0]")
    if not (0.0 <= cfg.panel_tilt_deg <= 90.0):
        raise ValueError("panel_tilt_deg must be in [0.0, 90.0]")


def air_mass_kasten_young(elevation_deg: float) -> float:
    if not math.isfinite(elevation_deg):
        raise ValueError("elevation_deg must be finite")
    elev = max(0.0, min(90.0, elevation_deg))
    denom = math.sin(math.radians(elev)) + 0.50572 * (elev + 6.07995) ** -1.6364
    return min(40.0, 1.0 / max(1e-6, denom))


def incidence_cosine(elevation_deg: float, panel_tilt_deg: float) -> float:
    if not math.isfinite(elevation_deg) or not math.isfinite(panel_tilt_deg):
        raise ValueError("elevation_deg and panel_tilt_deg must be finite")
    if elevation_deg <= 0.0:
        return 0.0
    eff = math.sin(math.radians(elevation_deg + panel_tilt_deg))
    return max(0.0, min(1.0, eff))


def estimate_solar_harvest(cfg: SolarConfig, elevation_deg: float) -> SolarEstimate:
    _validate_config(cfg)
    if not math.isfinite(elevation_deg):
        raise ValueError("elevation_deg must be finite")
    if elevation_deg <= 0.0:
        return SolarEstimate(math.inf, 0.0, 0.0, 0.0)
    am = air_mass_kasten_young(elevation_deg)
    dni = cfg.solar_constant_wm2 * (0.7 ** (am ** 0.678))
    cos_inc = incidence_cosine(elevation_deg, cfg.panel_tilt_deg)
    power = dni * cos_inc * cfg.wing_area_m2 * cfg.panel_efficiency
    return SolarEstimate(am, dni, cos_inc, power)
