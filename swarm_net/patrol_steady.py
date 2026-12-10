"""The nose catches home again after the body has taken the extra step."""

from __future__ import annotations

from dataclasses import dataclass

from swarm_net.patrol_battery_gate import BatteryGateConfig
from swarm_net.patrol_creep import CreepInput, patrol_creep
from swarm_net.patrol_sector_scorer import SectorCandidate, SectorScorerConfig
from swarm_net.patrol_turn import TurnInput, patrol_turn


@dataclass(frozen=True)
class SteadyInput:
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
    radius_m: float
    current_soc: float
    headwind_factor: float


@dataclass(frozen=True)
class SteadyOutput:
    x_m: float
    y_m: float
    heading_rad: float
    applied_rad: float
    speed_mps: float
    remaining_m: float
    switch: bool
    closure_mps: float


def patrol_steady(
    gate: BatteryGateConfig,
    score: SectorScorerConfig,
    inp: SteadyInput,
    nxt: list[SectorCandidate],
) -> SteadyOutput:
    """Turns the nose toward home only while the extra step is still short."""
    crept = patrol_creep(
        gate,
        score,
        CreepInput(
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
            inp.dt_s,
            inp.next_dt_s,
            inp.catch_dt_s,
            inp.press_dt_s,
            inp.quit_dt_s,
            inp.haul_dt_s,
            inp.true_dt_s,
            inp.inch_dt_s,
            inp.radius_m,
            inp.current_soc,
            inp.headwind_factor,
        ),
        nxt,
    )
    if crept.speed_mps > 0.0 and crept.remaining_m > 0.0:
        turned = patrol_turn(
            TurnInput(
                crept.x_m,
                crept.y_m,
                inp.home_x_m,
                inp.home_y_m,
                inp.hold_rad,
                crept.heading_rad,
                inp.steady_rate_rad_s,
                inp.steady_dt_s,
            )
        )
        heading_rad = turned.heading_rad
        applied_rad = turned.applied_rad
    else:
        heading_rad = crept.heading_rad
        applied_rad = 0.0
    return SteadyOutput(
        crept.x_m,
        crept.y_m,
        heading_rad,
        applied_rad,
        crept.speed_mps,
        crept.remaining_m,
        crept.switch,
        crept.closure_mps,
    )
