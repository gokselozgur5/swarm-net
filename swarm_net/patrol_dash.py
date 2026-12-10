"""Pace one step from the pose the vehicle already has."""

from __future__ import annotations

from dataclasses import dataclass

from swarm_net.patrol_capture import CaptureInput, CapturePose, evaluate_capture
from swarm_net.patrol_pace import PaceInput, patrol_pace
from swarm_net.patrol_time_to_go import TimeToGoInput, patrol_time_to_go
from swarm_net.patrol_track_step import TrackPose, TrackStepInput, step_patrol_track
from swarm_net.patrol_turn import TurnInput, patrol_turn


@dataclass(frozen=True)
class DashInput:
    x_m: float
    y_m: float
    target_x_m: float
    target_y_m: float
    hold_rad: float
    heading_rad: float
    max_speed_mps: float
    max_rate_rad_s: float
    dt_s: float
    radius_m: float


@dataclass(frozen=True)
class DashOutput:
    x_m: float
    y_m: float
    heading_rad: float
    applied_rad: float
    speed_mps: float
    remaining_m: float
    reached: bool
    captured: bool
    eta_s: float


def patrol_dash(inp: DashInput) -> DashOutput:
    """Holds inside the radius. Outside, walks at the paced speed and yaws from here."""
    target = CapturePose(inp.target_x_m, inp.target_y_m)
    here = evaluate_capture(CaptureInput(CapturePose(inp.x_m, inp.y_m), target, inp.radius_m))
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
    if here.captured:
        return DashOutput(
            inp.x_m,
            inp.y_m,
            turned.heading_rad,
            turned.applied_rad,
            0.0,
            here.distance_m,
            here.distance_m == 0.0,
            True,
            0.0,
        )
    speed_mps = patrol_pace(PaceInput(here.distance_m, inp.dt_s, inp.max_speed_mps))
    walked = step_patrol_track(
        TrackStepInput(
            TrackPose(inp.x_m, inp.y_m),
            TrackPose(inp.target_x_m, inp.target_y_m),
            speed_mps,
            inp.dt_s,
        )
    )
    eta_s = patrol_time_to_go(TimeToGoInput(walked.remaining_m, speed_mps))
    there = evaluate_capture(
        CaptureInput(CapturePose(walked.pose.x_m, walked.pose.y_m), target, inp.radius_m)
    )
    return DashOutput(
        walked.pose.x_m,
        walked.pose.y_m,
        turned.heading_rad,
        turned.applied_rad,
        speed_mps,
        walked.remaining_m,
        walked.reached,
        there.captured,
        eta_s,
    )
