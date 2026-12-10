"""Read the glance, then yaw in place from the heading the vehicle already has."""

from __future__ import annotations

from dataclasses import dataclass

from swarm_net.patrol_glance import GlanceInput, patrol_glance
from swarm_net.patrol_yaw_step import YawStepInput, step_patrol_yaw


@dataclass(frozen=True)
class LookInput:
    x_m: float
    y_m: float
    target_x_m: float
    target_y_m: float
    vx_mps: float
    vy_mps: float
    heading_rad: float
    hold_rad: float
    radius_m: float
    max_rate_rad_s: float
    dt_s: float


@dataclass(frozen=True)
class LookOutput:
    distance_m: float
    closure_mps: float
    captured: bool
    eta_s: float
    aim_rad: float
    error_rad: float
    applied_rad: float
    heading_rad: float


def patrol_look(inp: LookInput) -> LookOutput:
    """Glances from the current pose, then turns the current heading toward that aim."""
    seen = patrol_glance(
        GlanceInput(
            inp.x_m,
            inp.y_m,
            inp.target_x_m,
            inp.target_y_m,
            inp.vx_mps,
            inp.vy_mps,
            inp.heading_rad,
            inp.hold_rad,
            inp.radius_m,
        )
    )
    stepped = step_patrol_yaw(
        YawStepInput(inp.heading_rad, seen.error_rad, inp.max_rate_rad_s, inp.dt_s)
    )
    return LookOutput(
        seen.distance_m,
        seen.closure_mps,
        seen.captured,
        seen.eta_s,
        seen.aim_rad,
        seen.error_rad,
        stepped.applied_rad,
        stepped.heading_rad,
    )
