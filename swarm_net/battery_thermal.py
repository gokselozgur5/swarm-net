"""Battery thermal runaway and power derating model."""

import math
from dataclasses import dataclass
from enum import Enum


class ThermalAlert(str, Enum):
    """Thermal safety alert levels."""

    NOMINAL = "nominal"
    DERATED = "derated"
    CRITICAL = "critical"
    RUNAWAY = "runaway"


@dataclass(frozen=True)
class ThermalThresholds:
    """Temperature thresholds in degrees Celsius."""

    derate_start_c: float = 45.0
    derate_end_c: float = 60.0
    critical_c: float = 65.0
    runaway_c: float = 80.0
    min_derate_factor: float = 0.2


@dataclass(frozen=True)
class ThermalState:
    """Instantaneous battery thermal state."""

    temp_c: float
    ambient_c: float = 25.0
    heat_capacity_j_per_k: float = 900.0
    thermal_resistance_k_per_w: float = 1.5


def step_thermal_state(
    state: ThermalState,
    power_loss_w: float,
    dt_s: float,
) -> ThermalState:
    """Advance battery temperature by dt_s using a single-node RC model."""
    if not (
        math.isfinite(dt_s)
        and math.isfinite(power_loss_w)
        and math.isfinite(state.temp_c)
        and math.isfinite(state.ambient_c)
        and math.isfinite(state.heat_capacity_j_per_k)
        and math.isfinite(state.thermal_resistance_k_per_w)
    ):
        raise ValueError("thermal inputs must be finite")
    if power_loss_w < 0.0:
        raise ValueError("power_loss_w must be non-negative")
    if dt_s <= 0.0:
        raise ValueError("dt_s must be positive")
    if state.heat_capacity_j_per_k <= 0.0 or state.thermal_resistance_k_per_w <= 0.0:
        raise ValueError("thermal parameters must be positive")
    cooling_w = (state.temp_c - state.ambient_c) / state.thermal_resistance_k_per_w
    d_temp = ((power_loss_w - cooling_w) / state.heat_capacity_j_per_k) * dt_s
    return ThermalState(
        temp_c=state.temp_c + d_temp,
        ambient_c=state.ambient_c,
        heat_capacity_j_per_k=state.heat_capacity_j_per_k,
        thermal_resistance_k_per_w=state.thermal_resistance_k_per_w,
    )


def compute_derating_factor(
    temp_c: float,
    thresholds: ThermalThresholds = ThermalThresholds(),
) -> float:
    """Return the thermal power factor, or zero for a non-finite reading."""
    if not math.isfinite(temp_c):
        return 0.0
    if not math.isfinite(thresholds.derate_end_c):
        raise ValueError("derate_end_c must be finite")
    if not math.isfinite(thresholds.min_derate_factor):
        raise ValueError("min_derate_factor must be finite")
    if thresholds.min_derate_factor < 0.0:
        raise ValueError("min_derate_factor must be non-negative")
    if thresholds.min_derate_factor > 1.0:
        raise ValueError("min_derate_factor must be at most 1")
    if not math.isfinite(thresholds.derate_start_c):
        raise ValueError("derate_start_c must be finite")
    if thresholds.derate_start_c > thresholds.derate_end_c:
        raise ValueError("derate band must be ordered")
    if temp_c <= thresholds.derate_start_c:
        return 1.0
    if temp_c >= thresholds.derate_end_c:
        return thresholds.min_derate_factor
    span = thresholds.derate_end_c - thresholds.derate_start_c
    if span <= 0.0:
        return thresholds.min_derate_factor
    ratio = (temp_c - thresholds.derate_start_c) / span
    return 1.0 - ratio * (1.0 - thresholds.min_derate_factor)


def classify_thermal_alert(
    temp_c: float,
    thresholds: ThermalThresholds = ThermalThresholds(),
) -> ThermalAlert:
    """Classify battery temperature into a thermal safety alert level."""
    if not math.isfinite(temp_c):
        raise ValueError("temp_c must be finite")
    if not math.isfinite(thresholds.runaway_c):
        raise ValueError("runaway_c must be finite")
    if not math.isfinite(thresholds.critical_c):
        raise ValueError("critical_c must be finite")
    if thresholds.runaway_c < thresholds.critical_c:
        raise ValueError("thermal alert thresholds must be ordered")
    if not math.isfinite(thresholds.derate_start_c):
        raise ValueError("derate_start_c must be finite")
    if thresholds.critical_c < thresholds.derate_start_c:
        raise ValueError("thermal alert thresholds must be ordered")
    if temp_c >= thresholds.runaway_c:
        return ThermalAlert.RUNAWAY
    if temp_c >= thresholds.critical_c:
        return ThermalAlert.CRITICAL
    if temp_c >= thresholds.derate_start_c:
        return ThermalAlert.DERATED
    return ThermalAlert.NOMINAL
