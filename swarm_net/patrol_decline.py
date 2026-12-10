"""A refused new order yaws toward home. A taken one keeps the walk."""

from __future__ import annotations

from dataclasses import dataclass

from swarm_net.patrol_accept import AcceptInput, patrol_accept
from swarm_net.patrol_battery_gate import BatteryGateConfig, PatrolBatteryDecision
from swarm_net.patrol_turn import TurnInput, patrol_turn


@dataclass(frozen=True)
class DeclineInput:
    x_m: float
    y_m: float
    target_x_m: float
    target_y_m: float
    next_x_m: float
    next_y_m: float
    home_x_m: float
    home_y_m: float
    hold_rad: float
    heading_rad: float
    max_speed_mps: float
    max_rate_rad_s: float
    dt_s: float
    next_dt_s: float
    radius_m: float
    current_soc: float
    headwind_factor: float


@dataclass(frozen=True)
class DeclineOutput:
    x_m: float
    y_m: float
    heading_rad: float
    applied_rad: float
    speed_mps: float
    remaining_m: float
    captured: bool
    eta_s: float
    decision: PatrolBatteryDecision


def patrol_decline(cfg: BatteryGateConfig, inp: DeclineInput) -> DeclineOutput:
    """Walks a taken order. A refusal yaws toward home and does not walk."""
    taken = patrol_accept(
        cfg,
        AcceptInput(
            inp.x_m,
            inp.y_m,
            inp.target_x_m,
            inp.target_y_m,
            inp.next_x_m,
            inp.next_y_m,
            inp.home_x_m,
            inp.home_y_m,
            inp.hold_rad,
            inp.heading_rad,
            inp.max_speed_mps,
            inp.max_rate_rad_s,
            inp.dt_s,
            inp.next_dt_s,
            inp.radius_m,
            inp.current_soc,
            inp.headwind_factor,
        ),
    )
    if taken.decision == PatrolBatteryDecision.CONTINUE_PATROL:
        return DeclineOutput(
            taken.x_m,
            taken.y_m,
            taken.heading_rad,
            taken.applied_rad,
            taken.speed_mps,
            taken.remaining_m,
            taken.captured,
            taken.eta_s,
            taken.decision,
        )
    turned = patrol_turn(
        TurnInput(
            taken.x_m,
            taken.y_m,
            inp.home_x_m,
            inp.home_y_m,
            inp.hold_rad,
            taken.heading_rad,
            inp.max_rate_rad_s,
            inp.dt_s,
        )
    )
    return DeclineOutput(
        taken.x_m,
        taken.y_m,
        turned.heading_rad,
        turned.applied_rad,
        taken.speed_mps,
        taken.remaining_m,
        taken.captured,
        taken.eta_s,
        taken.decision,
    )
