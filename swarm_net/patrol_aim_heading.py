"""Aim bearing from the vehicle's current pose to the patrol target."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class AimPose:
    """Planar position in meters."""

    x_m: float
    y_m: float


@dataclass(frozen=True)
class AimHeadingInput:
    """Current pose, target, and the bearing to hold when the pose is already there."""

    pose: AimPose
    target: AimPose
    hold_rad: float


def validate_aim_heading(inp: AimHeadingInput) -> None:
    """Rejects a non-finite coordinate or hold bearing."""

    if not math.isfinite(inp.pose.x_m) or not math.isfinite(inp.pose.y_m):
        raise ValueError("pose must be finite")
    if not math.isfinite(inp.target.x_m) or not math.isfinite(inp.target.y_m):
        raise ValueError("target must be finite")
    if not math.isfinite(inp.hold_rad):
        raise ValueError("hold_rad must be finite")


def patrol_aim_heading(inp: AimHeadingInput) -> float:
    """Bearing from the current pose to the target. On the target, the hold is kept."""

    validate_aim_heading(inp)
    dx = inp.target.x_m - inp.pose.x_m
    dy = inp.target.y_m - inp.pose.y_m
    if dx == 0.0 and dy == 0.0:
        return inp.hold_rad
    return math.atan2(dy, dx)
