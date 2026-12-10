"""Closing speed of the step taken after the nose caught the leg."""

from __future__ import annotations

from dataclasses import dataclass

from swarm_net.patrol_battery_gate import BatteryGateConfig
from swarm_net.patrol_closure import ClosureInput, ClosurePose, evaluate_closure
from swarm_net.patrol_press import PressInput, patrol_press


@dataclass(frozen=True)
class GlideInput:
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
class GlideOutput:
    x_m: float
    y_m: float
    heading_rad: float
    speed_mps: float
    remaining_m: float
    captured: bool
    took_new: bool
    closure_mps: float


def patrol_glide(cfg: BatteryGateConfig, inp: GlideInput) -> GlideOutput:
    """Presses the caught leg, then reads the closing speed of that step."""
    pressed = patrol_press(
        cfg,
        PressInput(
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
            inp.press_dt_s,
            inp.radius_m,
            inp.current_soc,
            inp.headwind_factor,
        ),
    )
    aim_x, aim_y = (
        (inp.next_x_m, inp.next_y_m) if pressed.took_new else (inp.target_x_m, inp.target_y_m)
    )
    if pressed.remaining_m == 0.0 or pressed.speed_mps == 0.0:
        vx_mps, vy_mps = 0.0, 0.0
    else:
        scale = pressed.speed_mps / pressed.remaining_m
        vx_mps = (aim_x - pressed.x_m) * scale
        vy_mps = (aim_y - pressed.y_m) * scale
    closing = evaluate_closure(
        ClosureInput(
            ClosurePose(pressed.x_m, pressed.y_m),
            ClosurePose(aim_x, aim_y),
            vx_mps,
            vy_mps,
        )
    )
    return GlideOutput(
        pressed.x_m,
        pressed.y_m,
        pressed.heading_rad,
        pressed.speed_mps,
        pressed.remaining_m,
        pressed.captured,
        pressed.took_new,
        closing.closure_mps,
    )
