"""Closing speed toward the order that replaced the current one."""

from __future__ import annotations

from dataclasses import dataclass

from swarm_net.patrol_closure import ClosureInput, ClosurePose, evaluate_closure
from swarm_net.patrol_order import OrderInput, patrol_order


@dataclass(frozen=True)
class FollowInput:
    x_m: float
    y_m: float
    target_x_m: float
    target_y_m: float
    next_x_m: float
    next_y_m: float
    hold_rad: float
    heading_rad: float
    max_speed_mps: float
    max_rate_rad_s: float
    dt_s: float
    next_dt_s: float
    radius_m: float


@dataclass(frozen=True)
class FollowOutput:
    x_m: float
    y_m: float
    heading_rad: float
    speed_mps: float
    remaining_m: float
    captured: bool
    eta_s: float
    closure_mps: float


def patrol_follow(inp: FollowInput) -> FollowOutput:
    """Walks the new order, then reads the closing speed from the pose it reached."""
    ordered = patrol_order(
        OrderInput(
            inp.x_m,
            inp.y_m,
            inp.target_x_m,
            inp.target_y_m,
            inp.next_x_m,
            inp.next_y_m,
            inp.hold_rad,
            inp.heading_rad,
            inp.max_speed_mps,
            inp.max_rate_rad_s,
            inp.dt_s,
            inp.next_dt_s,
            inp.radius_m,
        )
    )
    if ordered.remaining_m == 0.0 or ordered.speed_mps == 0.0:
        vx_mps, vy_mps = 0.0, 0.0
    else:
        scale = ordered.speed_mps / ordered.remaining_m
        vx_mps = (inp.next_x_m - ordered.x_m) * scale
        vy_mps = (inp.next_y_m - ordered.y_m) * scale
    closing = evaluate_closure(
        ClosureInput(
            ClosurePose(ordered.x_m, ordered.y_m),
            ClosurePose(inp.next_x_m, inp.next_y_m),
            vx_mps,
            vy_mps,
        )
    )
    return FollowOutput(
        ordered.x_m,
        ordered.y_m,
        ordered.heading_rad,
        ordered.speed_mps,
        ordered.remaining_m,
        ordered.captured,
        ordered.eta_s,
        closing.closure_mps,
    )
