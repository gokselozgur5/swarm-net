"""Dash only while the battery gate says the patrol can continue."""

from __future__ import annotations

from dataclasses import dataclass

from swarm_net.patrol_battery_gate import BatteryGateConfig, PatrolBatteryDecision
from swarm_net.patrol_capture import CaptureInput, CapturePose, evaluate_capture
from swarm_net.patrol_dash import DashInput, patrol_dash
from swarm_net.patrol_round_trip import RoundTripInput, evaluate_round_trip


@dataclass(frozen=True)
class RunInput:
    x_m: float
    y_m: float
    target_x_m: float
    target_y_m: float
    home_x_m: float
    home_y_m: float
    hold_rad: float
    heading_rad: float
    max_speed_mps: float
    max_rate_rad_s: float
    dt_s: float
    radius_m: float
    current_soc: float
    headwind_factor: float


@dataclass(frozen=True)
class RunOutput:
    x_m: float
    y_m: float
    heading_rad: float
    applied_rad: float
    speed_mps: float
    remaining_m: float
    reached: bool
    captured: bool
    eta_s: float
    decision: PatrolBatteryDecision


def patrol_run(cfg: BatteryGateConfig, inp: RunInput) -> RunOutput:
    """Holds pose and heading unless the gate says continue. Then it dashes."""
    pose = CapturePose(inp.x_m, inp.y_m)
    leg = evaluate_capture(CaptureInput(pose, CapturePose(inp.target_x_m, inp.target_y_m), inp.radius_m))
    home = evaluate_capture(CaptureInput(pose, CapturePose(inp.home_x_m, inp.home_y_m), inp.radius_m))
    trip = evaluate_round_trip(
        cfg,
        RoundTripInput(leg.distance_m, home.distance_m, inp.current_soc, inp.headwind_factor),
    )
    if trip.decision != PatrolBatteryDecision.CONTINUE_PATROL:
        return RunOutput(
            inp.x_m,
            inp.y_m,
            inp.heading_rad,
            0.0,
            0.0,
            leg.distance_m,
            leg.distance_m == 0.0,
            leg.captured,
            0.0,
            trip.decision,
        )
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
    return RunOutput(
        dashed.x_m,
        dashed.y_m,
        dashed.heading_rad,
        dashed.applied_rad,
        dashed.speed_mps,
        dashed.remaining_m,
        dashed.reached,
        dashed.captured,
        dashed.eta_s,
        PatrolBatteryDecision.CONTINUE_PATROL,
    )
