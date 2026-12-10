"""A new order starts from the pose the current order just reached."""

from __future__ import annotations

from dataclasses import dataclass

from swarm_net.patrol_dash import DashInput, patrol_dash


@dataclass(frozen=True)
class OrderInput:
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
class OrderOutput:
    x_m: float
    y_m: float
    heading_rad: float
    applied_rad: float
    speed_mps: float
    remaining_m: float
    captured: bool
    eta_s: float


def patrol_order(inp: OrderInput) -> OrderOutput:
    """Walks the current target one tick, then the new target from that pose."""
    first = patrol_dash(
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
    second = patrol_dash(
        DashInput(
            first.x_m,
            first.y_m,
            inp.next_x_m,
            inp.next_y_m,
            inp.hold_rad,
            first.heading_rad,
            inp.max_speed_mps,
            inp.max_rate_rad_s,
            inp.next_dt_s,
            inp.radius_m,
        )
    )
    return OrderOutput(
        second.x_m,
        second.y_m,
        second.heading_rad,
        second.applied_rad,
        second.speed_mps,
        second.remaining_m,
        second.captured,
        second.eta_s,
    )
