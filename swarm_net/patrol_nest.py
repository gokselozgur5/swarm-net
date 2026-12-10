"""The short home leg finishes from the pose the nose just left."""

from __future__ import annotations

from dataclasses import dataclass

from swarm_net.patrol_battery_gate import BatteryGateConfig
from swarm_net.patrol_pace import PaceInput, patrol_pace
from swarm_net.patrol_sector_scorer import SectorCandidate, SectorScorerConfig
from swarm_net.patrol_steady import SteadyInput, patrol_steady
from swarm_net.patrol_track_step import TrackPose, TrackStepInput, step_patrol_track


@dataclass(frozen=True)
class NestInput:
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
class NestOutput:
    x_m: float
    y_m: float
    heading_rad: float
    applied_rad: float
    speed_mps: float
    remaining_m: float
    switch: bool


def patrol_nest(
    gate: BatteryGateConfig,
    score: SectorScorerConfig,
    inp: NestInput,
    nxt: list[SectorCandidate],
) -> NestOutput:
    """Finishes the home leg from the pose the steady left, when that leg is still short."""
    steadied = patrol_steady(
        gate,
        score,
        SteadyInput(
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
            inp.radius_m,
            inp.current_soc,
            inp.headwind_factor,
        ),
        nxt,
    )
    if steadied.speed_mps == 0.0 or steadied.remaining_m == 0.0:
        return NestOutput(
            steadied.x_m,
            steadied.y_m,
            steadied.heading_rad,
            steadied.applied_rad,
            steadied.speed_mps,
            steadied.remaining_m,
            steadied.switch,
        )
    speed_mps = patrol_pace(PaceInput(steadied.remaining_m, inp.nest_dt_s, inp.max_speed_mps))
    stepped = step_patrol_track(
        TrackStepInput(
            TrackPose(steadied.x_m, steadied.y_m),
            TrackPose(inp.home_x_m, inp.home_y_m),
            speed_mps,
            inp.nest_dt_s,
        )
    )
    return NestOutput(
        stepped.pose.x_m,
        stepped.pose.y_m,
        steadied.heading_rad,
        steadied.applied_rad,
        speed_mps,
        stepped.remaining_m,
        steadied.switch,
    )
