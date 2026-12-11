"""Advance a patrol track from the vehicle's current position toward a target."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class TrackPose:
    """Planar position in meters. The step starts here and does not snap to the origin."""

    x_m: float
    y_m: float


@dataclass(frozen=True)
class TrackStepInput:
    """Current pose, aim point, speed, and time step for one patrol track update."""

    pose: TrackPose
    target: TrackPose
    speed_mps: float
    dt_s: float


@dataclass(frozen=True)
class TrackStepOutput:
    """Pose after the step, distance still to the target, and whether the target was reached."""

    pose: TrackPose
    remaining_m: float
    reached: bool


def _finite(value: float, name: str) -> None:
    if not math.isfinite(value):
        raise ValueError(f"{name} must be finite")


def validate_track_step(inp: TrackStepInput) -> None:
    """Rejects non-finite coordinates and a non-positive time step."""

    _finite(inp.pose.x_m, "pose.x_m")
    _finite(inp.pose.y_m, "pose.y_m")
    _finite(inp.target.x_m, "target.x_m")
    _finite(inp.target.y_m, "target.y_m")
    if not math.isfinite(inp.speed_mps) or inp.speed_mps < 0.0:
        raise ValueError("speed_mps must be finite and >= 0")
    if not math.isfinite(inp.dt_s) or inp.dt_s <= 0.0:
        raise ValueError("dt_s must be finite and > 0")


def step_patrol_track(inp: TrackStepInput) -> TrackStepOutput:
    """Moves from the current pose toward the target by speed_mps * dt_s meters."""

    validate_track_step(inp)
    dx = inp.target.x_m - inp.pose.x_m
    dy = inp.target.y_m - inp.pose.y_m
    distance_m = math.hypot(dx, dy)
    travel_m = inp.speed_mps * inp.dt_s
    if distance_m <= travel_m:
        return TrackStepOutput(pose=inp.target, remaining_m=0.0, reached=True)
    scale = travel_m / distance_m
    x_m = inp.pose.x_m + dx * scale
    y_m = inp.pose.y_m + dy * scale
    arrived = x_m == inp.target.x_m and y_m == inp.target.y_m
    return TrackStepOutput(
        pose=TrackPose(x_m=x_m, y_m=y_m),
        remaining_m=0.0 if arrived else distance_m - travel_m,
        reached=arrived,
    )
