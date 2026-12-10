"""Hold or walk with the watch, and yaw from the pose the vehicle already has."""

from __future__ import annotations

from dataclasses import dataclass

from swarm_net.patrol_turn import TurnInput, patrol_turn
from swarm_net.patrol_watch import WatchInput, watch_patrol


@dataclass(frozen=True)
class EscortInput:
    x_m: float
    y_m: float
    target_x_m: float
    target_y_m: float
    hold_rad: float
    heading_rad: float
    speed_mps: float
    max_rate_rad_s: float
    dt_s: float
    radius_m: float


@dataclass(frozen=True)
class EscortOutput:
    x_m: float
    y_m: float
    heading_rad: float
    distance_m: float
    captured: bool
    eta_s: float
    aim_rad: float
    error_rad: float
    applied_rad: float


def patrol_escort(inp: EscortInput) -> EscortOutput:
    """Watches from the current pose, then turns from that same pose and heading."""
    watched = watch_patrol(
        WatchInput(
            inp.x_m,
            inp.y_m,
            inp.target_x_m,
            inp.target_y_m,
            inp.speed_mps,
            inp.dt_s,
            inp.radius_m,
        )
    )
    turned = patrol_turn(
        TurnInput(
            inp.x_m,
            inp.y_m,
            inp.target_x_m,
            inp.target_y_m,
            inp.hold_rad,
            inp.heading_rad,
            inp.max_rate_rad_s,
            inp.dt_s,
        )
    )
    return EscortOutput(
        watched.x_m,
        watched.y_m,
        turned.heading_rad,
        watched.distance_m,
        watched.captured,
        watched.eta_s,
        turned.aim_rad,
        turned.error_rad,
        turned.applied_rad,
    )
