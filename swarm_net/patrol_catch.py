"""The next tick yaws the remaining slip. The pose does not move."""

from __future__ import annotations

from dataclasses import dataclass

from swarm_net.patrol_battery_gate import BatteryGateConfig
from swarm_net.patrol_slip import SlipInput, patrol_slip
from swarm_net.patrol_yaw_step import YawStepInput, step_patrol_yaw


@dataclass(frozen=True)
class CatchInput:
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
    radius_m: float
    current_soc: float
    headwind_factor: float


@dataclass(frozen=True)
class CatchOutput:
    x_m: float
    y_m: float
    heading_rad: float
    applied_rad: float
    speed_mps: float
    remaining_m: float
    took_new: bool
    closure_mps: float
    slip_rad: float


def patrol_catch(cfg: BatteryGateConfig, inp: CatchInput) -> CatchOutput:
    """Yaws the remaining slip on its own tick. The pose stays where the slip left it."""
    slipped = patrol_slip(
        cfg,
        SlipInput(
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
            inp.dt_s,
            inp.next_dt_s,
            inp.radius_m,
            inp.current_soc,
            inp.headwind_factor,
        ),
    )
    if slipped.slip_rad == 0.0:
        heading_rad, applied_rad = slipped.heading_rad, 0.0
    else:
        turned = step_patrol_yaw(
            YawStepInput(slipped.heading_rad, slipped.slip_rad, inp.catch_rate_rad_s, inp.catch_dt_s)
        )
        heading_rad, applied_rad = turned.heading_rad, turned.applied_rad
    return CatchOutput(
        slipped.x_m,
        slipped.y_m,
        heading_rad,
        applied_rad,
        slipped.speed_mps,
        slipped.remaining_m,
        slipped.took_new,
        slipped.closure_mps,
        slipped.slip_rad,
    )
