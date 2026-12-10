"""Closing speed from the pose a paced dash just reached."""

from __future__ import annotations

from dataclasses import dataclass

from swarm_net.patrol_closure import ClosureInput, ClosurePose, evaluate_closure
from swarm_net.patrol_dash import DashInput, patrol_dash


@dataclass(frozen=True)
class AfterInput:
    x_m: float
    y_m: float
    target_x_m: float
    target_y_m: float
    hold_rad: float
    heading_rad: float
    max_speed_mps: float
    max_rate_rad_s: float
    dt_s: float
    radius_m: float


@dataclass(frozen=True)
class AfterOutput:
    x_m: float
    y_m: float
    heading_rad: float
    speed_mps: float
    remaining_m: float
    captured: bool
    eta_s: float
    closure_mps: float


def patrol_after(inp: AfterInput) -> AfterOutput:
    """Dashes from the current pose, then reads the closing speed from where it landed."""
    dashed = patrol_dash(
        DashInput(
            inp.x_m,
            inp.y_m,
            inp.target_x_m,
            inp.target_y_m,
            inp.hold_rad,
            inp.heading_rad,
            inp.max_speed_mps,
            inp.max_rate_rad_s,
            inp.dt_s,
            inp.radius_m,
        )
    )
    if dashed.remaining_m == 0.0 or dashed.speed_mps == 0.0:
        vx_mps, vy_mps = 0.0, 0.0
    else:
        scale = dashed.speed_mps / dashed.remaining_m
        vx_mps = (inp.target_x_m - dashed.x_m) * scale
        vy_mps = (inp.target_y_m - dashed.y_m) * scale
    closing = evaluate_closure(
        ClosureInput(
            ClosurePose(dashed.x_m, dashed.y_m),
            ClosurePose(inp.target_x_m, inp.target_y_m),
            vx_mps,
            vy_mps,
        )
    )
    return AfterOutput(
        dashed.x_m,
        dashed.y_m,
        dashed.heading_rad,
        dashed.speed_mps,
        dashed.remaining_m,
        dashed.captured,
        dashed.eta_s,
        closing.closure_mps,
    )
