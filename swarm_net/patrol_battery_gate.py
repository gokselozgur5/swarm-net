"""Energy-aware patrol versus return-to-home (RTH) decision atom."""

from dataclasses import dataclass
from enum import Enum
import math


class PatrolBatteryDecision(str, Enum):
    """Resulting patrol decision from battery gate evaluation."""

    CONTINUE_PATROL = "ContinuePatrol"
    RETURN_TO_CHARGE = "ReturnToCharge"
    EMERGENCY_LAND = "EmergencyLand"


@dataclass(frozen=True)
class BatteryGateConfig:
    """Configuration thresholds and burn rate for patrol battery gating."""

    min_reserve_soc: float
    emergency_soc: float
    soc_per_meter: float


@dataclass(frozen=True)
class BatteryGateInput:
    """Instantaneous telemetry input for battery gate evaluation."""

    current_soc: float
    distance_home_m: float
    headwind_factor: float


@dataclass(frozen=True)
class BatteryGateOutput:
    """Computed RTH energy requirement, reserve margin, and decision."""

    decision: PatrolBatteryDecision
    required_rth_soc: float
    margin_soc: float


def _validate_config(cfg: BatteryGateConfig) -> None:
    if not math.isfinite(cfg.min_reserve_soc) or not (0.0 < cfg.min_reserve_soc < 1.0):
        raise ValueError("min_reserve_soc must be finite and in (0.0, 1.0)")
    if not math.isfinite(cfg.emergency_soc) or not (0.0 < cfg.emergency_soc < cfg.min_reserve_soc):
        raise ValueError("emergency_soc must be finite and in (0.0, min_reserve_soc)")
    if not math.isfinite(cfg.soc_per_meter) or cfg.soc_per_meter <= 0.0:
        raise ValueError("soc_per_meter must be finite and > 0.0")


def _validate_input(inp: BatteryGateInput) -> None:
    if not math.isfinite(inp.current_soc) or not (0.0 <= inp.current_soc <= 1.0):
        raise ValueError("current_soc must be finite and in [0.0, 1.0]")
    if not math.isfinite(inp.distance_home_m) or inp.distance_home_m < 0.0:
        raise ValueError("distance_home_m must be finite and >= 0.0")
    if not math.isfinite(inp.headwind_factor) or inp.headwind_factor < 0.5:
        raise ValueError("headwind_factor must be finite and >= 0.5")


def evaluate_patrol_battery(
    cfg: BatteryGateConfig,
    inp: BatteryGateInput,
) -> BatteryGateOutput:
    """Evaluate whether to continue patrol, return to charge, or emergency land."""
    _validate_config(cfg)
    _validate_input(inp)

    required_rth_soc = inp.distance_home_m * cfg.soc_per_meter * inp.headwind_factor
    margin_soc = inp.current_soc - (required_rth_soc + cfg.min_reserve_soc)

    if inp.current_soc <= cfg.emergency_soc or inp.current_soc < required_rth_soc:
        decision = PatrolBatteryDecision.EMERGENCY_LAND
    elif margin_soc <= 0.0:
        decision = PatrolBatteryDecision.RETURN_TO_CHARGE
    else:
        decision = PatrolBatteryDecision.CONTINUE_PATROL

    return BatteryGateOutput(
        decision=decision,
        required_rth_soc=required_rth_soc,
        margin_soc=margin_soc,
    )
