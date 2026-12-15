"""Rate-limited turn from the current heading toward a signed heading error."""

from dataclasses import dataclass
import math

from swarm_net.angle_wrap_math import wrap_pi


@dataclass(frozen=True)
class YawStepInput:
    """Current heading, the signed error, the rate cap, and the time step."""

    heading_rad: float
    error_rad: float
    max_rate_rad_s: float
    dt_s: float


@dataclass(frozen=True)
class YawStepOutput:
    """Heading after the limited turn, and the turn that was actually applied."""

    heading_rad: float
    applied_rad: float


def validate_yaw_step(inp: YawStepInput) -> None:
    """Rejects a non-finite angle or a rate and time step that are not strictly positive."""

    if not math.isfinite(inp.heading_rad):
        raise ValueError("heading_rad must be finite")
    if not math.isfinite(inp.error_rad):
        raise ValueError("error_rad must be finite")
    if not math.isfinite(inp.max_rate_rad_s) or inp.max_rate_rad_s <= 0.0:
        raise ValueError("max_rate_rad_s must be finite and > 0")
    if not math.isfinite(inp.dt_s) or inp.dt_s <= 0.0:
        raise ValueError("dt_s must be finite and > 0")


def step_patrol_yaw(inp: YawStepInput) -> YawStepOutput:
    """Turns from the current heading by at most max_rate_rad_s * dt_s."""

    validate_yaw_step(inp)
    limit = inp.max_rate_rad_s * inp.dt_s
    applied_rad = min(max(inp.error_rad, -limit), limit)
    if (
        applied_rad == 0.0
        and -math.pi < inp.heading_rad < math.pi
    ):
        heading_rad = inp.heading_rad
    else:
        heading_rad = wrap_pi(inp.heading_rad + applied_rad)
    return YawStepOutput(
        heading_rad=heading_rad,
        applied_rad=applied_rad,
    )
