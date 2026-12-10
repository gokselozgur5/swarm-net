"""Hand the patrol off only after the sweep captures."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Optional

from swarm_net.patrol_handoff import HandoffInput, patrol_handoff
from swarm_net.patrol_sector_scorer import SectorCandidate, SectorScorerConfig
from swarm_net.patrol_sweep import SweepInput, patrol_sweep


@dataclass(frozen=True)
class CommitInput:
    x_m: float
    y_m: float
    target_x_m: float
    target_y_m: float
    hold_rad: float
    heading_rad: float
    speed_mps: float
    max_rate_rad_s: float
    dt_s: float
    vx_mps: float
    vy_mps: float
    radius_m: float


@dataclass(frozen=True)
class CommitOutput:
    x_m: float
    y_m: float
    heading_rad: float
    applied_rad: float
    remaining_m: float
    reached: bool
    distance_m: float
    closure_mps: float
    captured: bool
    eta_s: float
    switch: bool
    sector_id: Optional[int]
    score: Optional[float]


def patrol_commit(
    score: SectorScorerConfig, inp: CommitInput, nxt: list[SectorCandidate]
) -> CommitOutput:
    """Sweeps from the current pose. Scores the next sector only if that step captures."""
    swept = patrol_sweep(
        SweepInput(
            inp.x_m,
            inp.y_m,
            inp.target_x_m,
            inp.target_y_m,
            inp.hold_rad,
            inp.heading_rad,
            inp.speed_mps,
            inp.max_rate_rad_s,
            inp.dt_s,
            inp.vx_mps,
            inp.vy_mps,
            inp.radius_m,
        )
    )
    if swept.captured:
        handed = patrol_handoff(
            HandoffInput(swept.x_m, swept.y_m, inp.target_x_m, inp.target_y_m, inp.radius_m),
            score,
            nxt,
        )
        switch, sector_id, sector_score = handed.switch, handed.sector_id, handed.score
    else:
        switch, sector_id, sector_score = False, None, None
    return CommitOutput(
        swept.x_m,
        swept.y_m,
        swept.heading_rad,
        swept.applied_rad,
        swept.remaining_m,
        swept.reached,
        swept.distance_m,
        swept.closure_mps,
        swept.captured,
        swept.eta_s,
        switch,
        sector_id,
        sector_score,
    )
