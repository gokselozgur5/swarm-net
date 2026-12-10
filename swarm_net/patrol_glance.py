"""Range, closure, and heading error from the pose the vehicle already has."""

from __future__ import annotations

from dataclasses import dataclass

from swarm_net.patrol_picture import PictureInput, patrol_picture
from swarm_net.patrol_steer import SteerInput, patrol_steer


@dataclass(frozen=True)
class GlanceInput:
    x_m: float
    y_m: float
    target_x_m: float
    target_y_m: float
    vx_mps: float
    vy_mps: float
    heading_rad: float
    hold_rad: float
    radius_m: float


@dataclass(frozen=True)
class GlanceOutput:
    distance_m: float
    closure_mps: float
    captured: bool
    eta_s: float
    aim_rad: float
    error_rad: float


def patrol_glance(inp: GlanceInput) -> GlanceOutput:
    """Reads the picture and the heading error. The pose is not moved."""
    seen = patrol_picture(
        PictureInput(
            inp.x_m,
            inp.y_m,
            inp.target_x_m,
            inp.target_y_m,
            inp.vx_mps,
            inp.vy_mps,
            inp.radius_m,
        )
    )
    steered = patrol_steer(
        SteerInput(
            inp.x_m,
            inp.y_m,
            inp.target_x_m,
            inp.target_y_m,
            inp.hold_rad,
            inp.heading_rad,
        )
    )
    return GlanceOutput(
        seen.distance_m,
        seen.closure_mps,
        seen.captured,
        seen.eta_s,
        steered.aim_rad,
        steered.error_rad,
    )
