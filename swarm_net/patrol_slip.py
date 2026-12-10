"""Signed heading still required to face the leg that was just walked."""

from __future__ import annotations

from dataclasses import dataclass

from swarm_net.patrol_battery_gate import BatteryGateConfig
from swarm_net.patrol_draft import DraftInput, patrol_draft
from swarm_net.patrol_steer import SteerInput, patrol_steer


@dataclass(frozen=True)
class SlipInput:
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
class SlipOutput:
    x_m: float
    y_m: float
    heading_rad: float
    speed_mps: float
    remaining_m: float
    captured: bool
    took_new: bool
    closure_mps: float
    slip_rad: float


def patrol_slip(cfg: BatteryGateConfig, inp: SlipInput) -> SlipOutput:
    """Reads the walked leg, then the heading still short of that leg."""
    drafted = patrol_draft(
        cfg,
        DraftInput(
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
    aim_x, aim_y = (
        (inp.next_x_m, inp.next_y_m) if drafted.took_new else (inp.target_x_m, inp.target_y_m)
    )
    if drafted.remaining_m == 0.0:
        slip_rad = 0.0
    else:
        slip_rad = patrol_steer(
            SteerInput(drafted.x_m, drafted.y_m, aim_x, aim_y, inp.hold_rad, drafted.heading_rad)
        ).error_rad
    return SlipOutput(
        drafted.x_m,
        drafted.y_m,
        drafted.heading_rad,
        drafted.speed_mps,
        drafted.remaining_m,
        drafted.captured,
        drafted.took_new,
        drafted.closure_mps,
        slip_rad,
    )
