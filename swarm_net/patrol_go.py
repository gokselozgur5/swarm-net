"""Walk the patrol leg only when the round trip still fits the battery gate."""

from dataclasses import dataclass
import math

from swarm_net.patrol_battery_gate import BatteryGateConfig, PatrolBatteryDecision
from swarm_net.patrol_capture import CaptureInput, CapturePose, evaluate_capture
from swarm_net.patrol_round_trip import RoundTripInput, evaluate_round_trip
from swarm_net.patrol_watch import WatchInput, watch_patrol


@dataclass(frozen=True)
class GoInput:
    """Current pose, target, home, motion, radius, and the battery reading."""

    x_m: float
    y_m: float
    target_x_m: float
    target_y_m: float
    home_x_m: float
    home_y_m: float
    speed_mps: float
    dt_s: float
    radius_m: float
    current_soc: float
    headwind_factor: float


@dataclass(frozen=True)
class GoOutput:
    """Pose after the decision, the gate decision, and what the watch measured."""

    x_m: float
    y_m: float
    decision: PatrolBatteryDecision
    captured: bool
    distance_m: float
    eta_s: float


def patrol_go(cfg: BatteryGateConfig, inp: GoInput) -> GoOutput:
    """Holds the pose unless the round trip says continue. Then the watch may step."""

    here = evaluate_capture(
        CaptureInput(
            pose=CapturePose(x_m=inp.x_m, y_m=inp.y_m),
            target=CapturePose(x_m=inp.target_x_m, y_m=inp.target_y_m),
            radius_m=inp.radius_m,
        )
    )
    home_m = math.hypot(inp.home_x_m - inp.x_m, inp.home_y_m - inp.y_m)
    trip = evaluate_round_trip(
        cfg,
        RoundTripInput(
            leg_m=here.distance_m,
            home_m=home_m,
            current_soc=inp.current_soc,
            headwind_factor=inp.headwind_factor,
        ),
    )
    if trip.decision != PatrolBatteryDecision.CONTINUE_PATROL:
        return GoOutput(
            x_m=inp.x_m,
            y_m=inp.y_m,
            decision=trip.decision,
            captured=here.captured,
            distance_m=here.distance_m,
            eta_s=0.0,
        )
    watched = watch_patrol(
        WatchInput(
            x_m=inp.x_m,
            y_m=inp.y_m,
            target_x_m=inp.target_x_m,
            target_y_m=inp.target_y_m,
            speed_mps=inp.speed_mps,
            dt_s=inp.dt_s,
            radius_m=inp.radius_m,
        )
    )
    return GoOutput(
        x_m=watched.x_m,
        y_m=watched.y_m,
        decision=PatrolBatteryDecision.CONTINUE_PATROL,
        captured=watched.captured,
        distance_m=watched.distance_m,
        eta_s=watched.eta_s,
    )
