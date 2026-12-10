"""Distance from the current pose to the patrol target, against a capture radius."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class CapturePose:
    """Planar position in meters."""

    x_m: float
    y_m: float


@dataclass(frozen=True)
class CaptureInput:
    """Current pose, target, and the radius that counts as capture."""

    pose: CapturePose
    target: CapturePose
    radius_m: float


@dataclass(frozen=True)
class CaptureOutput:
    """Distance still to the target and whether it falls inside the radius."""

    distance_m: float
    captured: bool


def validate_capture(inp: CaptureInput) -> None:
    """Rejects a non-finite coordinate or a radius that is not strictly positive."""

    if not math.isfinite(inp.pose.x_m) or not math.isfinite(inp.pose.y_m):
        raise ValueError("pose must be finite")
    if not math.isfinite(inp.target.x_m) or not math.isfinite(inp.target.y_m):
        raise ValueError("target must be finite")
    if not math.isfinite(inp.radius_m) or inp.radius_m <= 0.0:
        raise ValueError("radius_m must be finite and > 0")


def evaluate_capture(inp: CaptureInput) -> CaptureOutput:
    """Distance from the current pose to the target. The pose itself stays put."""

    validate_capture(inp)
    dx = inp.target.x_m - inp.pose.x_m
    dy = inp.target.y_m - inp.pose.y_m
    distance_m = math.hypot(dx, dy)
    return CaptureOutput(distance_m=distance_m, captured=distance_m <= inp.radius_m)
