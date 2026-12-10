"""Stride from the current pose, then glance from the pose just reached."""

from __future__ import annotations

from dataclasses import dataclass

from swarm_net.patrol_glance import GlanceInput, patrol_glance
from swarm_net.patrol_stride import StrideInput, patrol_stride


@dataclass(frozen=True)
class SweepInput:
    x_m: float
    y_m: float
    target_x_m: float
    target_y_m: float
    hold_rad: float
    heading_rad: float
    speed_mps: float
    max_rate_rad_s: float
    dt_s: float
    vx_mps: float
    vy_mps: float
    radius_m: float


@dataclass(frozen=True)
class SweepOutput:
    x_m: float
    y_m: float
    heading_rad: float
    applied_rad: float
    remaining_m: float
    reached: bool
    distance_m: float
    closure_mps: float
    captured: bool
    eta_s: float
    aim_rad: float
    error_rad: float


def patrol_sweep(inp: SweepInput) -> SweepOutput:
    """Walks and yaws, then reads range and heading error from the pose just reached."""
    stepped = patrol_stride(
        StrideInput(
            inp.x_m,
            inp.y_m,
            inp.target_x_m,
            inp.target_y_m,
            inp.hold_rad,
            inp.heading_rad,
            inp.speed_mps,
            inp.max_rate_rad_s,
            inp.dt_s,
        )
    )
    seen = patrol_glance(
        GlanceInput(
            stepped.x_m,
            stepped.y_m,
            inp.target_x_m,
            inp.target_y_m,
            inp.vx_mps,
            inp.vy_mps,
            stepped.heading_rad,
            inp.hold_rad,
            inp.radius_m,
        )
    )
    return SweepOutput(
        stepped.x_m,
        stepped.y_m,
        stepped.heading_rad,
        stepped.applied_rad,
        stepped.remaining_m,
        stepped.reached,
        seen.distance_m,
        seen.closure_mps,
        seen.captured,
        seen.eta_s,
        seen.aim_rad,
        seen.error_rad,
    )
