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


def validate_mppt_config(cfg: MPPTConfig) -> None:
    """Validate MPPT voltage envelope, step size, and power hysteresis."""
    nums = (
        cfg.v_oc_nominal, cfg.v_mp_init, cfg.v_min, cfg.v_max,
        cfg.step_v, cfg.hysteresis_w, cfg.min_power_w,
    )
    if not all(math.isfinite(v) for v in nums):
        raise ValueError("all MPPTConfig fields must be finite")
    if not (0.0 < cfg.v_min <= cfg.v_mp_init <= cfg.v_max):
        raise ValueError("Require 0 < v_min <= v_mp_init <= v_max")
    if cfg.v_oc_nominal <= cfg.v_min or cfg.step_v <= 0.0:
        raise ValueError("v_oc_nominal must exceed v_min and step_v must be positive")
    if cfg.hysteresis_w < 0.0 or cfg.min_power_w < 0.0:
        raise ValueError("hysteresis_w and min_power_w must be non-negative")


def validate_solar_irradiance(irr: SolarIrradiance) -> None:
    """Validate solar irradiance inputs and sun elevation bounds."""
    nums = (
        irr.direct_normal_wm2, irr.diffuse_horizontal_wm2,
        irr.sun_azimuth_deg, irr.sun_elevation_deg,
        irr.ambient_temp_c, irr.cloud_factor,
    )
    if not all(math.isfinite(v) for v in nums):
        raise ValueError("all SolarIrradiance fields must be finite")
    if irr.direct_normal_wm2 < 0.0 or irr.diffuse_horizontal_wm2 < 0.0:
        raise ValueError("irradiance components must be non-negative")
    if not (-90.0 <= irr.sun_elevation_deg <= 90.0):
        raise ValueError("sun_elevation_deg must be in [-90, 90]")
    if not (0.0 <= irr.cloud_factor <= 1.0):
        raise ValueError("cloud_factor must be in [0, 1]")


def sun_unit_vector_ned(azimuth_deg: float, elevation_deg: float) -> tuple[float, float, float]:
    """Return NED unit vector pointing from observer toward the sun."""
    if not (math.isfinite(azimuth_deg) and math.isfinite(elevation_deg)):
        raise ValueError("sun azimuth and elevation must be finite")
    az, el = math.radians(azimuth_deg), math.radians(elevation_deg)
    cos_el = math.cos(el)
    return (cos_el * math.cos(az), cos_el * math.sin(az), -math.sin(el))


def wing_up_vector_ned(att: WingAttitude) -> tuple[float, float, float]:
    """Compute NED unit normal of upper wing surface from roll, pitch, and heading."""
    if not all(math.isfinite(v) for v in (att.roll_deg, att.pitch_deg, att.heading_deg)):
        raise ValueError("WingAttitude angles must be finite")
    phi = math.radians(att.roll_deg)
    theta = math.radians(att.pitch_deg)
    psi = math.radians(att.heading_deg)
    x2 = -math.cos(phi) * math.sin(theta)
    y2 = math.sin(phi)
    z2 = -math.cos(phi) * math.cos(theta)
    n = x2 * math.cos(psi) - y2 * math.sin(psi)
    e = x2 * math.sin(psi) + y2 * math.cos(psi)
    return (n, e, z2)


def solar_incidence_cos(att: WingAttitude, sun_azimuth_deg: float, sun_elevation_deg: float) -> float:
    """Compute clamped cosine of solar incidence angle on the upper wing surface."""
    if sun_elevation_deg <= 0.0:
        return 0.0
    wn, we, wd = wing_up_vector_ned(att)
    sn, se, sd = sun_unit_vector_ned(sun_azimuth_deg, sun_elevation_deg)
    return max(0.0, wn * sn + we * se + wd * sd)
