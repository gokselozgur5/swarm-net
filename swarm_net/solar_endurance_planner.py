"""Diurnal solar UAV irradiance harvest and overnight endurance planner."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class SolarEnduranceConfig:
    wing_area_m2: float
    panel_efficiency: float
    mppt_efficiency: float
    cruise_power_w: float
    avionics_power_w: float
    battery_capacity_wh: float
    reserve_fraction: float
    daylight_hours: float


@dataclass(frozen=True)
class SolarEnduranceReport:
    harvested_wh: float
    day_load_wh: float
    night_load_wh: float
    end_of_day_wh: float
    dawn_margin_wh: float
    overnight_sustainable: bool


def validate_config(cfg: SolarEnduranceConfig) -> None:
    vals = (
        cfg.wing_area_m2, cfg.panel_efficiency, cfg.mppt_efficiency,
        cfg.cruise_power_w, cfg.avionics_power_w, cfg.battery_capacity_wh,
        cfg.reserve_fraction, cfg.daylight_hours,
    )
    if any(not math.isfinite(v) for v in vals):
        raise ValueError("configuration values must be finite")
    if cfg.wing_area_m2 <= 0.0 or cfg.battery_capacity_wh <= 0.0:
        raise ValueError("positive area and capacity required")
    if not (0.0 <= cfg.panel_efficiency <= 1.0 and 0.0 <= cfg.mppt_efficiency <= 1.0):
        raise ValueError("efficiency must be in [0, 1]")
    if not (0.0 <= cfg.reserve_fraction <= 1.0 and 0.0 <= cfg.daylight_hours <= 24.0):
        raise ValueError("reserve or daylight out of range")
    if cfg.cruise_power_w < 0.0 or cfg.avionics_power_w < 0.0:
        raise ValueError("power cannot be negative")


def evaluate_diurnal_balance(
    cfg: SolarEnduranceConfig, mean_irradiance_w_m2: float, initial_soc_fraction: float
) -> SolarEnduranceReport:
    validate_config(cfg)
    if not (math.isfinite(mean_irradiance_w_m2) and math.isfinite(initial_soc_fraction)):
        raise ValueError("irradiance and initial SOC must be finite")
    if mean_irradiance_w_m2 < 0.0 or not (0.0 <= initial_soc_fraction <= 1.0):
        raise ValueError("invalid irradiance or initial SOC")
    harvest_w = mean_irradiance_w_m2 * cfg.wing_area_m2 * cfg.panel_efficiency * cfg.mppt_efficiency
    harvested_wh = harvest_w * cfg.daylight_hours
    total_power_w = cfg.cruise_power_w + cfg.avionics_power_w
    day_load_wh = total_power_w * cfg.daylight_hours
    night_load_wh = total_power_w * (24.0 - cfg.daylight_hours)
    initial_wh = initial_soc_fraction * cfg.battery_capacity_wh
    end_of_day_wh = min(cfg.battery_capacity_wh, max(0.0, initial_wh + harvested_wh - day_load_wh))
    dawn_margin_wh = end_of_day_wh - night_load_wh - cfg.reserve_fraction * cfg.battery_capacity_wh
    return SolarEnduranceReport(
        harvested_wh=harvested_wh, day_load_wh=day_load_wh, night_load_wh=night_load_wh,
        end_of_day_wh=end_of_day_wh, dawn_margin_wh=dawn_margin_wh,
        overnight_sustainable=dawn_margin_wh >= 0.0,
    )


def max_sustainable_cruise_power_w(cfg: SolarEnduranceConfig, mean_irradiance_w_m2: float) -> float:
    validate_config(cfg)
    if not math.isfinite(mean_irradiance_w_m2) or mean_irradiance_w_m2 < 0.0:
        raise ValueError("irradiance must be finite and non-negative")
    harvested_wh = (
        mean_irradiance_w_m2 * cfg.wing_area_m2 * cfg.panel_efficiency * cfg.mppt_efficiency * cfg.daylight_hours
    )
    return max(0.0, harvested_wh / 24.0 - cfg.avionics_power_w)
