"""Aim from the current pose, then rate-limit the turn of the current heading."""

from __future__ import annotations

from dataclasses import dataclass

from swarm_net.patrol_steer import SteerInput, patrol_steer
from swarm_net.patrol_yaw_step import YawStepInput, step_patrol_yaw


@dataclass(frozen=True)
class TurnInput:
    x_m: float
    y_m: float
    target_x_m: float
    target_y_m: float
    hold_rad: float
    heading_rad: float
    max_rate_rad_s: float
    dt_s: float


@dataclass(frozen=True)
class TurnOutput:
    aim_rad: float
    error_rad: float
    applied_rad: float
    heading_rad: float


def patrol_turn(inp: TurnInput) -> TurnOutput:
    """Aims from the current pose, then advances the heading within the yaw-rate cap."""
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
    stepped = step_patrol_yaw(
        YawStepInput(inp.heading_rad, steered.error_rad, inp.max_rate_rad_s, inp.dt_s)
    )
    return TurnOutput(steered.aim_rad, steered.error_rad, stepped.applied_rad, stepped.heading_rad)
