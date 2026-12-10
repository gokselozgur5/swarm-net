"""One more step toward home after the nose has caught the track."""

from __future__ import annotations

from dataclasses import dataclass

from swarm_net.patrol_battery_gate import BatteryGateConfig
from swarm_net.patrol_pace import PaceInput, patrol_pace
from swarm_net.patrol_sector_scorer import SectorCandidate, SectorScorerConfig
from swarm_net.patrol_track_step import TrackPose, TrackStepInput, step_patrol_track
from swarm_net.patrol_true import TrueInput, patrol_true


@dataclass(frozen=True)
class InchInput:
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
    dt_s: float
    next_dt_s: float
    catch_dt_s: float
    press_dt_s: float
    quit_dt_s: float
    haul_dt_s: float
    true_dt_s: float
    inch_dt_s: float
    radius_m: float
    current_soc: float
    headwind_factor: float


@dataclass(frozen=True)
class InchOutput:
    x_m: float
    y_m: float
    heading_rad: float
    applied_rad: float
    speed_mps: float
    remaining_m: float
    switch: bool


def patrol_inch(
    gate: BatteryGateConfig,
    score: SectorScorerConfig,
    inp: InchInput,
    nxt: list[SectorCandidate],
) -> InchOutput:
    """Takes one more step toward home only while the previous step was still short."""
    trued = patrol_true(
        gate,
        score,
        TrueInput(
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
            inp.radius_m,
            inp.current_soc,
            inp.headwind_factor,
        ),
        nxt,
    )
    if trued.speed_mps == 0.0 or trued.remaining_m == 0.0:
        return InchOutput(
            trued.x_m,
            trued.y_m,
            trued.heading_rad,
            trued.applied_rad,
            trued.speed_mps,
            trued.remaining_m,
            trued.switch,
        )
    speed_mps = patrol_pace(PaceInput(trued.remaining_m, inp.inch_dt_s, inp.max_speed_mps))
    stepped = step_patrol_track(
        TrackStepInput(
            TrackPose(trued.x_m, trued.y_m),
            TrackPose(inp.home_x_m, inp.home_y_m),
            speed_mps,
            inp.inch_dt_s,
        )
    )
    return InchOutput(
        stepped.pose.x_m,
        stepped.pose.y_m,
        trued.heading_rad,
        trued.applied_rad,
        speed_mps,
        stepped.remaining_m,
        trued.switch,
    )
