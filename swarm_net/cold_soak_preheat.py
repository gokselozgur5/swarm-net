"""Sub-zero LiPo battery preheat duration, energy, and readiness estimator."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class ColdSoakConfig:
    """Physical configuration for a LiPo pack and its resistive preheat pad."""

    pack_mass_kg: float = 1.2
    specific_heat_j_per_kg_k: float = 1000.0
    heater_power_w: float = 35.0
    ambient_loss_w_per_k: float = 0.45
    target_temp_c: float = 15.0
    pack_capacity_wh: float = 222.0


@dataclass(frozen=True)
class PreheatEstimate:
    """Output of a cold-soak preheat estimation."""

    duration_s: float
    energy_wh: float
    soc_cost_frac: float
    takeoff_ready: bool
    reachable: bool


def _unreachable() -> PreheatEstimate:
    return PreheatEstimate(
        duration_s=0.0,
        energy_wh=0.0,
        soc_cost_frac=0.0,
        takeoff_ready=False,
        reachable=False,
    )


def estimate_preheat(
    pack_temp_c: float,
    ambient_temp_c: float,
    config: ColdSoakConfig = ColdSoakConfig(),
) -> PreheatEstimate:
    """Estimate preheat duration, energy cost, and takeoff readiness."""
    values = (
        pack_temp_c,
        ambient_temp_c,
        config.pack_mass_kg,
        config.specific_heat_j_per_kg_k,
        config.heater_power_w,
        config.ambient_loss_w_per_k,
        config.target_temp_c,
        config.pack_capacity_wh,
    )
    if not all(math.isfinite(v) for v in values):
        return _unreachable()
    if (
        config.pack_mass_kg <= 0.0
        or config.specific_heat_j_per_kg_k <= 0.0
        or config.heater_power_w <= 0.0
        or config.ambient_loss_w_per_k < 0.0
        or config.pack_capacity_wh <= 0.0
    ):
        return _unreachable()
    if pack_temp_c >= config.target_temp_c:
        return PreheatEstimate(0.0, 0.0, 0.0, True, True)
    thermal_cap = config.pack_mass_kg * config.specific_heat_j_per_kg_k
    if config.ambient_loss_w_per_k == 0.0:
        duration_s = thermal_cap * (config.target_temp_c - pack_temp_c) / config.heater_power_w
    else:
        t_eq = ambient_temp_c + config.heater_power_w / config.ambient_loss_w_per_k
        if t_eq <= config.target_temp_c:
            return _unreachable()
        tau = thermal_cap / config.ambient_loss_w_per_k
        duration_s = tau * math.log((t_eq - pack_temp_c) / (t_eq - config.target_temp_c))
    energy_wh = (config.heater_power_w * duration_s) / 3600.0
    soc_cost_frac = min(1.0, max(0.0, energy_wh / config.pack_capacity_wh))
    return PreheatEstimate(duration_s, energy_wh, soc_cost_frac, False, True)
