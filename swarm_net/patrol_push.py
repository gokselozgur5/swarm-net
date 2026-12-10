"""One more step along the order that just left home."""

from __future__ import annotations

from dataclasses import dataclass

from swarm_net.patrol_battery_gate import BatteryGateConfig
from swarm_net.patrol_bear import BearInput, patrol_bear
from swarm_net.patrol_pace import PaceInput, patrol_pace
from swarm_net.patrol_sector_scorer import SectorCandidate, SectorScorerConfig
from swarm_net.patrol_track_step import TrackPose, TrackStepInput, step_patrol_track


@dataclass(frozen=True)
class PushInput:
    x_m: float
    y_m: float
    target_x_m: float
    target_y_m: float
    next_x_m: float
    next_y_m: float
    home_x_m: float
    home_y_m: float
    depart_x_m: float
    depart_y_m: float
    hold_rad: float
    heading_rad: float
    max_speed_mps: float
    max_rate_rad_s: float
    catch_rate_rad_s: float
    quit_rate_rad_s: float
    true_rate_rad_s: float
    steady_rate_rad_s: float
    depart_rate_rad_s: float
    bear_rate_rad_s: float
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
    depart_dt_s: float
    bear_dt_s: float
    push_dt_s: float
    radius_m: float
    current_soc: float
    headwind_factor: float


@dataclass(frozen=True)
class PushOutput:
    x_m: float
    y_m: float
    heading_rad: float
    applied_rad: float
    speed_mps: float
    remaining_m: float
    departed: bool


def patrol_push(
    gate: BatteryGateConfig,
    score: SectorScorerConfig,
    inp: PushInput,
    nxt: list[SectorCandidate],
) -> PushOutput:
    """Takes one more step along the new order only while that departure is still short."""
    borne = patrol_bear(
        gate,
        score,
        BearInput(
            inp.x_m,
            inp.y_m,
            inp.target_x_m,
            inp.target_y_m,
            inp.next_x_m,
            inp.next_y_m,
            inp.home_x_m,
            inp.home_y_m,
            inp.depart_x_m,
            inp.depart_y_m,
            inp.hold_rad,
            inp.heading_rad,
            inp.max_speed_mps,
            inp.max_rate_rad_s,
            inp.catch_rate_rad_s,
            inp.quit_rate_rad_s,
            inp.true_rate_rad_s,
            inp.steady_rate_rad_s,
            inp.depart_rate_rad_s,
            inp.bear_rate_rad_s,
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
            inp.depart_dt_s,
            inp.bear_dt_s,
            inp.radius_m,
            inp.current_soc,
            inp.headwind_factor,
        ),
        nxt,
    )
    if (not borne.departed) or borne.speed_mps == 0.0 or borne.remaining_m == 0.0:
        return PushOutput(
            borne.x_m,
            borne.y_m,
            borne.heading_rad,
            borne.applied_rad,
            borne.speed_mps,
            borne.remaining_m,
            borne.departed,
        )
    speed_mps = patrol_pace(PaceInput(borne.remaining_m, inp.push_dt_s, inp.max_speed_mps))
    stepped = step_patrol_track(
        TrackStepInput(
            TrackPose(borne.x_m, borne.y_m),
            TrackPose(inp.depart_x_m, inp.depart_y_m),
            speed_mps,
            inp.push_dt_s,
        )
    )
    return PushOutput(
        stepped.pose.x_m,
        stepped.pose.y_m,
        borne.heading_rad,
        borne.applied_rad,
        speed_mps,
        stepped.remaining_m,
        borne.departed,
    )
