"""One more step along the leg after the nose has caught it."""

from __future__ import annotations

from dataclasses import dataclass

from swarm_net.patrol_battery_gate import BatteryGateConfig
from swarm_net.patrol_capture import CaptureInput, CapturePose, evaluate_capture
from swarm_net.patrol_catch import CatchInput, patrol_catch
from swarm_net.patrol_pace import PaceInput, patrol_pace
from swarm_net.patrol_time_to_go import TimeToGoInput, patrol_time_to_go
from swarm_net.patrol_track_step import TrackPose, TrackStepInput, step_patrol_track


@dataclass(frozen=True)
class PressInput:
    x_m: float
    y_m: float
    target_x_m: float
    target_y_m: float
    next_x_m: float
    next_y_m: float
    home_x_m: float
    home_y_m: float
    hold_rad: float
    heading_rad: float
    max_speed_mps: float
    max_rate_rad_s: float
    catch_rate_rad_s: float
    dt_s: float
    next_dt_s: float
    catch_dt_s: float
    press_dt_s: float
    radius_m: float
    current_soc: float
    headwind_factor: float


@dataclass(frozen=True)
class PressOutput:
    x_m: float
    y_m: float
    heading_rad: float
    speed_mps: float
    remaining_m: float
    captured: bool
    eta_s: float
    took_new: bool


def patrol_press(cfg: BatteryGateConfig, inp: PressInput) -> PressOutput:
    """Steps along the caught leg when that leg was actually flown. The heading stays."""
    caught = patrol_catch(
        cfg,
        CatchInput(
            inp.x_m,
            inp.y_m,
            inp.target_x_m,
            inp.target_y_m,
            inp.next_x_m,
            inp.next_y_m,
            inp.home_x_m,
            inp.home_y_m,
            inp.hold_rad,
            inp.heading_rad,
            inp.max_speed_mps,
            inp.max_rate_rad_s,
            inp.catch_rate_rad_s,
            inp.dt_s,
            inp.next_dt_s,
            inp.catch_dt_s,
            inp.radius_m,
            inp.current_soc,
            inp.headwind_factor,
        ),
    )
    aim_x, aim_y = (inp.next_x_m, inp.next_y_m) if caught.took_new else (inp.target_x_m, inp.target_y_m)
    if caught.speed_mps == 0.0 or caught.remaining_m == 0.0:
        here = evaluate_capture(
            CaptureInput(CapturePose(caught.x_m, caught.y_m), CapturePose(aim_x, aim_y), inp.radius_m)
        )
        return PressOutput(
            caught.x_m,
            caught.y_m,
            caught.heading_rad,
            0.0,
            caught.remaining_m,
            here.captured,
            0.0,
            caught.took_new,
        )
    speed_mps = patrol_pace(PaceInput(caught.remaining_m, inp.press_dt_s, inp.max_speed_mps))
    stepped = step_patrol_track(
        TrackStepInput(TrackPose(caught.x_m, caught.y_m), TrackPose(aim_x, aim_y), speed_mps, inp.press_dt_s)
    )
    here = evaluate_capture(
        CaptureInput(
            CapturePose(stepped.pose.x_m, stepped.pose.y_m),
            CapturePose(aim_x, aim_y),
            inp.radius_m,
        )
    )
    eta_s = patrol_time_to_go(TimeToGoInput(stepped.remaining_m, speed_mps))
    return PressOutput(
        stepped.pose.x_m,
        stepped.pose.y_m,
        caught.heading_rad,
        speed_mps,
        stepped.remaining_m,
        here.captured,
        eta_s,
        caught.took_new,
    )
