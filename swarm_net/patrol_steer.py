"""Heading error from the vehicle's current heading to the aim from its pose."""

from dataclasses import dataclass
import math

from swarm_net.angle_wrap_math import shortest_diff
from swarm_net.patrol_aim_heading import AimHeadingInput, AimPose, patrol_aim_heading


@dataclass(frozen=True)
class SteerInput:
    """Current pose, target, hold bearing, and the heading the vehicle already has."""

    x_m: float
    y_m: float
    target_x_m: float
    target_y_m: float
    hold_rad: float
    heading_rad: float


@dataclass(frozen=True)
class SteerOutput:
    """Aim bearing and the signed turn still required, both in radians."""

    aim_rad: float
    error_rad: float


def patrol_steer(inp: SteerInput) -> SteerOutput:
    """Aim from the current pose, then the shortest turn from the current heading."""

    aim_rad = patrol_aim_heading(
        AimHeadingInput(
            pose=AimPose(x_m=inp.x_m, y_m=inp.y_m),
            target=AimPose(x_m=inp.target_x_m, y_m=inp.target_y_m),
            hold_rad=inp.hold_rad,
        )
    )
    raw = aim_rad - inp.heading_rad
    if -math.pi <= raw < math.pi:
        error_rad = raw
    else:
        error_rad = shortest_diff(inp.heading_rad, aim_rad)
    return SteerOutput(aim_rad=aim_rad, error_rad=error_rad)
