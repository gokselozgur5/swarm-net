"""Closing speed from the vehicle's current pose toward the patrol target."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class ClosurePose:
    """Planar position in meters."""

    x_m: float
    y_m: float


@dataclass(frozen=True)
class ClosureInput:
    """Current pose, target, and planar velocity."""

    pose: ClosurePose
    target: ClosurePose
    vx_mps: float
    vy_mps: float


@dataclass(frozen=True)
class ClosureOutput:
    """Range to the target and the component of velocity toward it."""

    distance_m: float
    closure_mps: float


def validate_closure(inp: ClosureInput) -> None:
    """Rejects a non-finite coordinate or velocity component."""

    if not math.isfinite(inp.pose.x_m) or not math.isfinite(inp.pose.y_m):
        raise ValueError("pose must be finite")
    if not math.isfinite(inp.target.x_m) or not math.isfinite(inp.target.y_m):
        raise ValueError("target must be finite")
    if not math.isfinite(inp.vx_mps) or not math.isfinite(inp.vy_mps):
        raise ValueError("velocity must be finite")


def evaluate_closure(inp: ClosureInput) -> ClosureOutput:
    """Range and closing speed. The pose stays where it is."""

    validate_closure(inp)
    dx = inp.target.x_m - inp.pose.x_m
    dy = inp.target.y_m - inp.pose.y_m
    distance_m = math.hypot(dx, dy)
    if distance_m == 0.0:
        return ClosureOutput(distance_m=0.0, closure_mps=0.0)
    closure_mps = (inp.vx_mps * dx + inp.vy_mps * dy) / distance_m
    return ClosureOutput(distance_m=distance_m, closure_mps=closure_mps)
