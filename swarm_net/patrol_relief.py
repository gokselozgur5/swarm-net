"""Hand the patrol to the next sector only after a continue that captures."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Optional

from swarm_net.patrol_battery_gate import BatteryGateConfig, PatrolBatteryDecision
from swarm_net.patrol_handoff import HandoffInput, patrol_handoff
from swarm_net.patrol_recall import RecallInput, patrol_recall
from swarm_net.patrol_sector_scorer import SectorCandidate, SectorScorerConfig


@dataclass(frozen=True)
class ReliefInput:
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
class ReliefOutput:
    x_m: float
    y_m: float
    heading_rad: float
    applied_rad: float
    decision: PatrolBatteryDecision
    captured: bool
    distance_m: float
    eta_s: float
    switch: bool
    sector_id: Optional[int]
    score: Optional[float]


def patrol_relief(
    gate: BatteryGateConfig,
    score: SectorScorerConfig,
    inp: ReliefInput,
    nxt: list[SectorCandidate],
) -> ReliefOutput:
    """Recalls first. Scores the next sector only after a continue that captures."""
    went = patrol_recall(
        gate,
        RecallInput(
            inp.x_m,
            inp.y_m,
            inp.target_x_m,
            inp.target_y_m,
            inp.home_x_m,
            inp.home_y_m,
            inp.hold_rad,
            inp.heading_rad,
            inp.speed_mps,
            inp.max_rate_rad_s,
            inp.dt_s,
            inp.radius_m,
            inp.current_soc,
            inp.headwind_factor,
        ),
    )
    if went.decision == PatrolBatteryDecision.CONTINUE_PATROL:
        handed = patrol_handoff(
            HandoffInput(went.x_m, went.y_m, inp.target_x_m, inp.target_y_m, inp.radius_m),
            score,
            nxt,
        )
        switch, sector_id, sector_score = handed.switch, handed.sector_id, handed.score
    else:
        switch, sector_id, sector_score = False, None, None
    return ReliefOutput(
        went.x_m,
        went.y_m,
        went.heading_rad,
        went.applied_rad,
        went.decision,
        went.captured,
        went.distance_m,
        went.eta_s,
        switch,
        sector_id,
        sector_score,
    )
