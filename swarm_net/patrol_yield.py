"""The old station yields only when the new order was refused and that station is in hand."""

from __future__ import annotations

from dataclasses import dataclass

from swarm_net.patrol_battery_gate import BatteryGateConfig
from swarm_net.patrol_grip import GripInput, patrol_grip
from swarm_net.patrol_handoff import HandoffInput, patrol_handoff
from swarm_net.patrol_sector_scorer import SectorCandidate, SectorScorerConfig


@dataclass(frozen=True)
class YieldInput:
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
class YieldOutput:
    x_m: float
    y_m: float
    heading_rad: float
    applied_rad: float
    speed_mps: float
    remaining_m: float
    captured: bool
    eta_s: float
    took_new: bool
    switch: bool
    sector_id: int | None
    sector_score: float | None


def patrol_yield(
    gate: BatteryGateConfig,
    score: SectorScorerConfig,
    inp: YieldInput,
    nxt: list[SectorCandidate],
) -> YieldOutput:
    """Grips, then scores a handoff only from a captured old station."""
    held = patrol_grip(
        gate,
        GripInput(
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
    if (not held.took_new) and held.captured:
        handed = patrol_handoff(
            HandoffInput(held.x_m, held.y_m, inp.target_x_m, inp.target_y_m, inp.radius_m),
            score,
            nxt,
        )
        switch, sector_id, sector_score = handed.switch, handed.sector_id, handed.score
    else:
        switch, sector_id, sector_score = False, None, None
    return YieldOutput(
        held.x_m,
        held.y_m,
        held.heading_rad,
        held.applied_rad,
        held.speed_mps,
        held.remaining_m,
        held.captured,
        held.eta_s,
        held.took_new,
        switch,
        sector_id,
        sector_score,
    )
