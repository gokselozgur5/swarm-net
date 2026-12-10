"""Operator picture: range, closing speed, capture, and eta from the current pose."""

from dataclasses import dataclass
import math

from swarm_net.patrol_capture import CaptureInput, CapturePose, evaluate_capture
from swarm_net.patrol_closure import ClosureInput, ClosurePose, evaluate_closure
from swarm_net.patrol_time_to_go import TimeToGoInput, patrol_time_to_go


@dataclass(frozen=True)
class PictureInput:
    """Current pose, target, velocity, and the capture radius."""

    x_m: float
    y_m: float
    target_x_m: float
    target_y_m: float
    vx_mps: float
    vy_mps: float
    radius_m: float


@dataclass(frozen=True)
class PictureOutput:
    """What the operator sees without moving the vehicle."""

    distance_m: float
    closure_mps: float
    captured: bool
    eta_s: float


def patrol_picture(inp: PictureInput) -> PictureOutput:
    """Reads range, closure, capture, and eta. The pose stays where it is."""

    here = evaluate_capture(
        CaptureInput(
            pose=CapturePose(x_m=inp.x_m, y_m=inp.y_m),
            target=CapturePose(x_m=inp.target_x_m, y_m=inp.target_y_m),
            radius_m=inp.radius_m,
        )
    )
    closing = evaluate_closure(
        ClosureInput(
            pose=ClosurePose(x_m=inp.x_m, y_m=inp.y_m),
            target=ClosurePose(x_m=inp.target_x_m, y_m=inp.target_y_m),
            vx_mps=inp.vx_mps,
            vy_mps=inp.vy_mps,
        )
    )
    if here.captured:
        eta_s = 0.0
    else:
        eta_s = patrol_time_to_go(
            TimeToGoInput(remaining_m=here.distance_m, speed_mps=math.hypot(inp.vx_mps, inp.vy_mps))
        )
    return PictureOutput(
        distance_m=here.distance_m,
        closure_mps=closing.closure_mps,
        captured=here.captured,
        eta_s=eta_s,
    )
