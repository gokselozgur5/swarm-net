"""Walk and turn from the pose and heading the vehicle already has."""

from __future__ import annotations

from dataclasses import dataclass

from swarm_net.patrol_track_step import TrackPose, TrackStepInput, step_patrol_track
from swarm_net.patrol_turn import TurnInput, patrol_turn


@dataclass(frozen=True)
class StrideInput:
    x_m: float
    y_m: float
    target_x_m: float
    target_y_m: float
    hold_rad: float
    heading_rad: float
    speed_mps: float
    max_rate_rad_s: float
    dt_s: float


@dataclass(frozen=True)
class StrideOutput:
    x_m: float
    y_m: float
    heading_rad: float
    remaining_m: float
    reached: bool
    aim_rad: float
    error_rad: float
    applied_rad: float


def patrol_stride(inp: StrideInput) -> StrideOutput:
    """Walks toward the target and turns toward the aim, both from the current pose."""
    walked = step_patrol_track(
        TrackStepInput(
            TrackPose(inp.x_m, inp.y_m),
            TrackPose(inp.target_x_m, inp.target_y_m),
            inp.speed_mps,
            inp.dt_s,
        )
    )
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
    return StrideOutput(
        walked.pose.x_m,
        walked.pose.y_m,
        turned.heading_rad,
        walked.remaining_m,
        walked.reached,
        turned.aim_rad,
        turned.error_rad,
        turned.applied_rad,
    )
