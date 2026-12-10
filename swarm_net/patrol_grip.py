"""Yaw toward home only when neither the new order nor the old leg can be walked."""

from __future__ import annotations

from dataclasses import dataclass

from swarm_net.patrol_battery_gate import BatteryGateConfig
from swarm_net.patrol_stick import StickInput, patrol_stick
from swarm_net.patrol_turn import TurnInput, patrol_turn


@dataclass(frozen=True)
class GripInput:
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
    dt_s: float
    next_dt_s: float
    radius_m: float
    current_soc: float
    headwind_factor: float


@dataclass(frozen=True)
class GripOutput:
    x_m: float
    y_m: float
    heading_rad: float
    applied_rad: float
    speed_mps: float
    remaining_m: float
    captured: bool
    eta_s: float
    took_new: bool


def patrol_grip(cfg: BatteryGateConfig, inp: GripInput) -> GripOutput:
    """Keeps a walked heading. Yaws toward home only when nothing was walked."""
    stuck = patrol_stick(
        cfg,
        StickInput(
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
    held = (not stuck.took_new) and stuck.speed_mps == 0.0 and (not stuck.captured)
    if not held:
        return GripOutput(
            stuck.x_m,
            stuck.y_m,
            stuck.heading_rad,
            stuck.applied_rad,
            stuck.speed_mps,
            stuck.remaining_m,
            stuck.captured,
            stuck.eta_s,
            stuck.took_new,
        )
    turned = patrol_turn(
        TurnInput(
            stuck.x_m,
            stuck.y_m,
            inp.home_x_m,
            inp.home_y_m,
            inp.hold_rad,
            stuck.heading_rad,
            inp.max_rate_rad_s,
            inp.dt_s,
        )
    )
    return GripOutput(
        stuck.x_m,
        stuck.y_m,
        turned.heading_rad,
        turned.applied_rad,
        stuck.speed_mps,
        stuck.remaining_m,
        stuck.captured,
        stuck.eta_s,
        stuck.took_new,
    )
