"""Yaw toward home when the battery gate ends the run. Otherwise keep the run."""

from __future__ import annotations

from dataclasses import dataclass

from swarm_net.patrol_battery_gate import BatteryGateConfig, PatrolBatteryDecision
from swarm_net.patrol_run import RunInput, patrol_run
from swarm_net.patrol_turn import TurnInput, patrol_turn


@dataclass(frozen=True)
class RecoverInput:
    x_m: float
    y_m: float
    target_x_m: float
    target_y_m: float
    home_x_m: float
    home_y_m: float
    hold_rad: float
    heading_rad: float
    max_speed_mps: float
    max_rate_rad_s: float
    dt_s: float
    radius_m: float
    current_soc: float
    headwind_factor: float


@dataclass(frozen=True)
class RecoverOutput:
    x_m: float
    y_m: float
    heading_rad: float
    applied_rad: float
    speed_mps: float
    remaining_m: float
    captured: bool
    eta_s: float
    decision: PatrolBatteryDecision


def patrol_recover(cfg: BatteryGateConfig, inp: RecoverInput) -> RecoverOutput:
    """Keeps the run while the gate says continue. Otherwise yaws toward home in place."""
    went = patrol_run(
        cfg,
        RunInput(
            inp.x_m,
            inp.y_m,
            inp.target_x_m,
            inp.target_y_m,
            inp.home_x_m,
            inp.home_y_m,
            inp.hold_rad,
            inp.heading_rad,
            inp.max_speed_mps,
            inp.max_rate_rad_s,
            inp.dt_s,
            inp.radius_m,
            inp.current_soc,
            inp.headwind_factor,
        ),
    )
    if went.decision == PatrolBatteryDecision.CONTINUE_PATROL:
        return RecoverOutput(
            went.x_m,
            went.y_m,
            went.heading_rad,
            went.applied_rad,
            went.speed_mps,
            went.remaining_m,
            went.captured,
            went.eta_s,
            went.decision,
        )
    turned = patrol_turn(
        TurnInput(
            went.x_m,
            went.y_m,
            inp.home_x_m,
            inp.home_y_m,
            inp.hold_rad,
            went.heading_rad,
            inp.max_rate_rad_s,
            inp.dt_s,
        )
    )
    return RecoverOutput(
        went.x_m,
        went.y_m,
        turned.heading_rad,
        turned.applied_rad,
        went.speed_mps,
        went.remaining_m,
        went.captured,
        went.eta_s,
        went.decision,
    )
