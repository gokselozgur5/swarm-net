"""One patrol tick: advance from the current pose, then report time to go."""

from dataclasses import dataclass

from swarm_net.patrol_time_to_go import TimeToGoInput, patrol_time_to_go
from swarm_net.patrol_track_step import TrackPose, TrackStepInput, step_patrol_track


@dataclass(frozen=True)
class LegTickInput:
    """Current pose, aim point, speed, and time step for one composed patrol tick."""

    pose: TrackPose
    target: TrackPose
    speed_mps: float
    dt_s: float


@dataclass(frozen=True)
class LegTickOutput:
    """Pose after the step, distance left, arrival flag, and seconds remaining."""

    pose: TrackPose
    remaining_m: float
    reached: bool
    eta_s: float


def tick_patrol_leg(inp: LegTickInput) -> LegTickOutput:
    """Advances the pose, then converts the distance still left into seconds."""

    stepped = step_patrol_track(
        TrackStepInput(
            pose=inp.pose,
            target=inp.target,
            speed_mps=inp.speed_mps,
            dt_s=inp.dt_s,
        )
    )
    eta_s = patrol_time_to_go(
        TimeToGoInput(remaining_m=stepped.remaining_m, speed_mps=inp.speed_mps)
    )
    return LegTickOutput(
        pose=stepped.pose,
        remaining_m=stepped.remaining_m,
        reached=stepped.reached,
        eta_s=eta_s,
    )
