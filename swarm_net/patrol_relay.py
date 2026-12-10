"""Hand off only after a continue that captures."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Optional

from swarm_net.patrol_battery_gate import BatteryGateConfig, PatrolBatteryDecision
from swarm_net.patrol_handoff import HandoffInput, patrol_handoff
from swarm_net.patrol_run import RunInput, patrol_run
from swarm_net.patrol_sector_scorer import SectorCandidate, SectorScorerConfig


@dataclass(frozen=True)
class RelayInput:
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
class RelayOutput:
    x_m: float
    y_m: float
    heading_rad: float
    speed_mps: float
    remaining_m: float
    captured: bool
    eta_s: float
    decision: PatrolBatteryDecision
    switch: bool
    sector_id: Optional[int]
    score: Optional[float]


def patrol_relay(
    gate: BatteryGateConfig,
    score: SectorScorerConfig,
    inp: RelayInput,
    nxt: list[SectorCandidate],
) -> RelayOutput:
    """Runs first. Scores the next sector only after a continue that captures."""
    went = patrol_run(
        gate,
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
    if went.decision == PatrolBatteryDecision.CONTINUE_PATROL and went.captured:
        handed = patrol_handoff(
            HandoffInput(went.x_m, went.y_m, inp.target_x_m, inp.target_y_m, inp.radius_m),
            score,
            nxt,
        )
        switch, sector_id, sector_score = handed.switch, handed.sector_id, handed.score
    else:
        switch, sector_id, sector_score = False, None, None
    return RelayOutput(
        went.x_m,
        went.y_m,
        went.heading_rad,
        went.speed_mps,
        went.remaining_m,
        went.captured,
        went.eta_s,
        went.decision,
        switch,
        sector_id,
        sector_score,
    )
