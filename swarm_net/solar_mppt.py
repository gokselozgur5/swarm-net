"""Solar fixed-wing MPPT tracker and net energy balance estimator."""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass
from enum import Enum
import math


class EnduranceMode(str, Enum):
    """Operational net energy regime for solar-assisted flight."""

    NET_SURPLUS = "net_surplus"
    SUSTAINING = "sustaining"
    NET_DEFICIT = "net_deficit"
    NIGHT_DRAIN = "night_drain"


@dataclass(frozen=True)
class SolarPanelConfig:
    """Photovoltaic wing surface and thermal derating parameters."""

    wing_area_m2: float = 1.2
    panel_fill_factor: float = 0.85
    cell_efficiency: float = 0.22
    mppt_efficiency: float = 0.96
    temp_coeff_per_c: float = -0.004
    stc_temp_c: float = 25.0
    noct_temp_c: float = 45.0
    albedo_factor: float = 0.15


@dataclass(frozen=True)
class MPPTConfig:
    """Perturb-and-Observe MPPT controller tuning parameters."""

    v_oc_nominal: float = 21.6
    v_mp_init: float = 17.5
    v_min: float = 10.0
    v_max: float = 24.0
    step_v: float = 0.25
    hysteresis_w: float = 0.1
    min_power_w: float = 0.5


@dataclass(frozen=True)
class WingAttitude:
    """Fixed-wing body Euler angles in degrees (Z-down NED convention)."""

    roll_deg: float = 0.0
    pitch_deg: float = 0.0
    heading_deg: float = 0.0


@dataclass(frozen=True)
class SolarIrradiance:
    """Atmospheric solar irradiance and ambient thermal state."""

    direct_normal_wm2: float
    diffuse_horizontal_wm2: float
    sun_azimuth_deg: float
    sun_elevation_deg: float
    ambient_temp_c: float = 20.0
    cloud_factor: float = 1.0


def validate_solar_panel_config(cfg: SolarPanelConfig) -> None:
    """Validate photovoltaic wing geometry, efficiency, and thermal coefficients."""
    nums = (
        cfg.wing_area_m2, cfg.panel_fill_factor, cfg.cell_efficiency,
        cfg.mppt_efficiency, cfg.temp_coeff_per_c, cfg.stc_temp_c,
        cfg.noct_temp_c, cfg.albedo_factor,
    )
    if not all(math.isfinite(v) for v in nums):
        raise ValueError("all SolarPanelConfig fields must be finite")
    if cfg.wing_area_m2 <= 0.0:
        raise ValueError("wing_area_m2 must be positive")
    if not (0.0 < cfg.panel_fill_factor <= 1.0 and 0.0 < cfg.cell_efficiency <= 1.0 and 0.0 < cfg.mppt_efficiency <= 1.0):
        raise ValueError("fill factor and efficiencies must be in (0, 1]")
    if cfg.temp_coeff_per_c > 0.0 or not (0.0 <= cfg.albedo_factor <= 1.0):
        raise ValueError("temp_coeff_per_c must be <= 0 and albedo_factor in [0, 1]")
