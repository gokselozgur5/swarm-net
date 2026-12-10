"""A vehicle that has finished the home leg hands the station."""

from __future__ import annotations

from dataclasses import dataclass

from swarm_net.patrol_battery_gate import BatteryGateConfig
from swarm_net.patrol_handoff import HandoffInput, patrol_handoff
from swarm_net.patrol_nest import NestInput, patrol_nest
from swarm_net.patrol_sector_scorer import SectorCandidate, SectorScorerConfig


@dataclass(frozen=True)
class RoostInput:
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
    catch_rate_rad_s: float
    quit_rate_rad_s: float
    true_rate_rad_s: float
    steady_rate_rad_s: float
    dt_s: float
    next_dt_s: float
    catch_dt_s: float
    press_dt_s: float
    quit_dt_s: float
    haul_dt_s: float
    true_dt_s: float
    inch_dt_s: float
    steady_dt_s: float
    nest_dt_s: float
    radius_m: float
    current_soc: float
    headwind_factor: float


@dataclass(frozen=True)
class RoostOutput:
    x_m: float
    y_m: float
    heading_rad: float
    remaining_m: float
    switch: bool
    sector_id: int | None
    score: float | None


def patrol_roost(
    gate: BatteryGateConfig,
    score: SectorScorerConfig,
    inp: RoostInput,
    nxt: list[SectorCandidate],
) -> RoostOutput:
    """Hands the station only when the nest has finished on home."""
    nested = patrol_nest(
        gate,
        score,
        NestInput(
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
            inp.catch_rate_rad_s,
            inp.quit_rate_rad_s,
            inp.true_rate_rad_s,
            inp.steady_rate_rad_s,
            inp.dt_s,
            inp.next_dt_s,
            inp.catch_dt_s,
            inp.press_dt_s,
            inp.quit_dt_s,
            inp.haul_dt_s,
            inp.true_dt_s,
            inp.inch_dt_s,
            inp.steady_dt_s,
            inp.nest_dt_s,
            inp.radius_m,
            inp.current_soc,
            inp.headwind_factor,
        ),
        nxt,
    )
    if nested.remaining_m == 0.0:
        handed = patrol_handoff(
            HandoffInput(nested.x_m, nested.y_m, inp.home_x_m, inp.home_y_m, inp.radius_m),
            score,
            nxt,
        )
        switch = handed.switch
        sector_id = handed.sector_id
        sector_score = handed.score
    else:
        switch = False
        sector_id = None
        sector_score = None
    return RoostOutput(
        nested.x_m,
        nested.y_m,
        nested.heading_rad,
        nested.remaining_m,
        switch,
        sector_id,
        sector_score,
    )
