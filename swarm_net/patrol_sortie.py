"""Walk and yaw only while the battery gate says the patrol can continue."""

from __future__ import annotations

from dataclasses import dataclass

from swarm_net.patrol_battery_gate import BatteryGateConfig, PatrolBatteryDecision
from swarm_net.patrol_go import GoInput, patrol_go
from swarm_net.patrol_turn import TurnInput, patrol_turn


@dataclass(frozen=True)
class SortieInput:
    x_m: float
    y_m: float
    target_x_m: float
    target_y_m: float
    home_x_m: float
    home_y_m: float
    hold_rad: float
    heading_rad: float
    speed_mps: float
    max_rate_rad_s: float
    dt_s: float
    radius_m: float
    current_soc: float
    headwind_factor: float


@dataclass(frozen=True)
class SortieOutput:
    x_m: float
    y_m: float
    heading_rad: float
    applied_rad: float
    decision: PatrolBatteryDecision
    captured: bool
    distance_m: float
    eta_s: float


def patrol_sortie(cfg: BatteryGateConfig, inp: SortieInput) -> SortieOutput:
    """Holds pose and heading unless the gate says continue. Then it walks and yaws."""
    went = patrol_go(
        cfg,
        GoInput(
            inp.x_m,
            inp.y_m,
            inp.target_x_m,
            inp.target_y_m,
            inp.home_x_m,
            inp.home_y_m,
            inp.speed_mps,
            inp.dt_s,
            inp.radius_m,
            inp.current_soc,
            inp.headwind_factor,
        ),
    )
    if went.decision != PatrolBatteryDecision.CONTINUE_PATROL:
        return SortieOutput(
            went.x_m,
            went.y_m,
            inp.heading_rad,
            0.0,
            went.decision,
            went.captured,
            went.distance_m,
            went.eta_s,
        )
    turned = patrol_turn(
        TurnInput(
            inp.x_m,
            inp.y_m,
            inp.target_x_m,
            inp.target_y_m,
            inp.hold_rad,
            inp.heading_rad,
            inp.max_rate_rad_s,
            inp.dt_s,
        )
    )
    return SortieOutput(
        went.x_m,
        went.y_m,
        turned.heading_rad,
        turned.applied_rad,
        PatrolBatteryDecision.CONTINUE_PATROL,
        went.captured,
        went.distance_m,
        went.eta_s,
    )
