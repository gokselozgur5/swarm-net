"""Battery gate on the remaining patrol leg plus the return home."""

from dataclasses import dataclass
import math

from swarm_net.patrol_battery_gate import (
    BatteryGateConfig,
    BatteryGateInput,
    BatteryGateOutput,
    evaluate_patrol_battery,
)


@dataclass(frozen=True)
class RoundTripInput:
    """Remaining leg, return home, state of charge, and headwind for one round trip."""

    leg_m: float
    home_m: float
    current_soc: float
    headwind_factor: float


def validate_round_trip(inp: RoundTripInput) -> None:
    """Rejects a non-finite or negative leg or return distance."""

    if not math.isfinite(inp.leg_m) or inp.leg_m < 0.0:
        raise ValueError("leg_m must be finite and >= 0")
    if not math.isfinite(inp.home_m) or inp.home_m < 0.0:
        raise ValueError("home_m must be finite and >= 0")


def evaluate_round_trip(cfg: BatteryGateConfig, inp: RoundTripInput) -> BatteryGateOutput:
    """Evaluates the battery gate on leg_m + home_m. The pose is not moved."""

    validate_round_trip(inp)
    return evaluate_patrol_battery(
        cfg,
        BatteryGateInput(
            current_soc=inp.current_soc,
            distance_home_m=inp.leg_m + inp.home_m,
            headwind_factor=inp.headwind_factor,
        ),
    )
