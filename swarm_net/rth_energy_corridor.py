"""Wind-adjusted return-to-home (RTH) energy reserve and point-of-no-return guard."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class RthCorridorConfig:
    """Configuration for the RTH energy corridor calculator."""

    cruise_airspeed_mps: float
    power_draw_watts: float
    reserve_fraction: float


@dataclass(frozen=True)
class RthCorridorEstimate:
    """Computed RTH energy corridor metrics and mandatory RTH decision."""

    rth_groundspeed_mps: float
    rth_energy_wh: float
    reserve_wh: float
    required_wh: float
    energy_margin_wh: float
    point_of_no_return_m: float
    must_rth: bool


def evaluate_rth_corridor(
    cfg: RthCorridorConfig,
    distance_to_home_m: float,
    headwind_mps: float,
    available_energy_wh: float,
) -> RthCorridorEstimate:
    """Evaluate wind-adjusted RTH energy requirements, PNR distance, and RTH trigger."""
    vals = (
        cfg.cruise_airspeed_mps,
        cfg.power_draw_watts,
        cfg.reserve_fraction,
        distance_to_home_m,
        headwind_mps,
        available_energy_wh,
    )
    if any(not math.isfinite(v) for v in vals):
        raise ValueError("All RTH corridor inputs must be finite.")
    if cfg.cruise_airspeed_mps <= 0.0 or cfg.power_draw_watts <= 0.0:
        raise ValueError("Airspeed and power draw must be positive.")
    if not (0.0 <= cfg.reserve_fraction < 1.0):
        raise ValueError("Reserve fraction must be in [0.0, 1.0).")
    if distance_to_home_m < 0.0 or available_energy_wh < 0.0:
        raise ValueError("Distance and available energy must be non-negative.")
    if headwind_mps >= cfg.cruise_airspeed_mps:
        raise ValueError("Headwind meets or exceeds cruise airspeed; RTH is unflyable.")

    rth_groundspeed_mps = cfg.cruise_airspeed_mps - headwind_mps
    rth_time_h = (distance_to_home_m / rth_groundspeed_mps) / 3600.0
    rth_energy_wh = cfg.power_draw_watts * rth_time_h
    reserve_wh = available_energy_wh * cfg.reserve_fraction
    required_wh = rth_energy_wh + reserve_wh
    energy_margin_wh = available_energy_wh - required_wh
    usable_wh = available_energy_wh * (1.0 - cfg.reserve_fraction)
    point_of_no_return_m = (usable_wh / cfg.power_draw_watts) * 3600.0 * rth_groundspeed_mps

    return RthCorridorEstimate(
        rth_groundspeed_mps=rth_groundspeed_mps,
        rth_energy_wh=rth_energy_wh,
        reserve_wh=reserve_wh,
        required_wh=required_wh,
        energy_margin_wh=energy_margin_wh,
        point_of_no_return_m=point_of_no_return_m,
        must_rth=energy_margin_wh <= 0.0,
    )
