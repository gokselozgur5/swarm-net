"""Hold inside the capture radius. Otherwise step the leg and measure again."""

from dataclasses import dataclass

from swarm_net.patrol_capture import CaptureInput, CapturePose, evaluate_capture
from swarm_net.patrol_leg_tick import LegTickInput, tick_patrol_leg
from swarm_net.patrol_track_step import TrackPose


@dataclass(frozen=True)
class WatchInput:
    """Current pose, aim point, speed, time step, and capture radius."""

    x_m: float
    y_m: float
    target_x_m: float
    target_y_m: float
    speed_mps: float
    dt_s: float
    radius_m: float


@dataclass(frozen=True)
class WatchOutput:
    """Pose after the watch, range to the target, capture flag, and seconds left."""

    x_m: float
    y_m: float
    distance_m: float
    captured: bool
    eta_s: float


def watch_patrol(inp: WatchInput) -> WatchOutput:
    """Stays put inside the radius. Outside, advances and measures again."""

    target = CapturePose(x_m=inp.target_x_m, y_m=inp.target_y_m)
    here = evaluate_capture(
        CaptureInput(
            pose=CapturePose(x_m=inp.x_m, y_m=inp.y_m),
            target=target,
            radius_m=inp.radius_m,
        )
    )
    if here.captured:
        return WatchOutput(
            x_m=inp.x_m,
            y_m=inp.y_m,
            distance_m=here.distance_m,
            captured=True,
            eta_s=0.0,
        )
    stepped = tick_patrol_leg(
        LegTickInput(
            pose=TrackPose(x_m=inp.x_m, y_m=inp.y_m),
            target=TrackPose(x_m=inp.target_x_m, y_m=inp.target_y_m),
            speed_mps=inp.speed_mps,
            dt_s=inp.dt_s,
        )
    )
    there = evaluate_capture(
        CaptureInput(
            pose=CapturePose(x_m=stepped.pose.x_m, y_m=stepped.pose.y_m),
            target=target,
            radius_m=inp.radius_m,
        )
    )
    return WatchOutput(
        x_m=stepped.pose.x_m,
        y_m=stepped.pose.y_m,
        distance_m=there.distance_m,
        captured=there.captured,
        eta_s=stepped.eta_s,
    )
