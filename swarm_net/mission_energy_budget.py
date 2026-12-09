"""Pre-flight and in-flight remaining-range and RTL energy-reserve calculator."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class EnergyBudgetConfig:
    battery_capacity_wh: float
    reserve_fraction: float
    cruise_speed_mps: float
    cruise_power_w: float


@dataclass(frozen=True)
class EnergyBudgetReport:
    remaining_energy_wh: float
    rtl_energy_required_wh: float
    max_range_m: float
    feasible: bool


def evaluate_energy_budget(
    cfg: EnergyBudgetConfig,
    soc_fraction: float,
    rtl_distance_m: float,
    headwind_mps: float = 0.0,
) -> EnergyBudgetReport:
    vals = (
        cfg.battery_capacity_wh, cfg.reserve_fraction, cfg.cruise_speed_mps,
        cfg.cruise_power_w, soc_fraction, rtl_distance_m, headwind_mps,
    )
    if any(not math.isfinite(v) for v in vals):
        raise ValueError("non-finite input")
    if cfg.battery_capacity_wh <= 0.0 or cfg.cruise_power_w <= 0.0:
        raise ValueError("capacity and power must be positive")
    if not (0.0 <= cfg.reserve_fraction <= 1.0) or not (0.0 <= soc_fraction <= 1.0):
        raise ValueError("fractions must be within [0.0, 1.0]")
    if rtl_distance_m < 0.0:
        raise ValueError("rtl_distance_m must be non-negative")
    ground_speed = cfg.cruise_speed_mps - headwind_mps
    if ground_speed <= 0.0:
        raise ValueError("ground speed must be positive under headwind")
    usable = max(soc_fraction - cfg.reserve_fraction, 0.0)
    remaining_wh = cfg.battery_capacity_wh * usable
    rtl_wh = cfg.cruise_power_w * ((rtl_distance_m / ground_speed) / 3600.0)
    max_range_m = ground_speed * (remaining_wh / cfg.cruise_power_w) * 3600.0
    return EnergyBudgetReport(remaining_wh, rtl_wh, max_range_m, remaining_wh >= rtl_wh)
