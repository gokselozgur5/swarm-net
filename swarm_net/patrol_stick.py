"""A refused new order keeps walking the old leg when that leg still fits."""

from __future__ import annotations

from dataclasses import dataclass

from swarm_net.patrol_battery_gate import BatteryGateConfig, PatrolBatteryDecision
from swarm_net.patrol_capture import CaptureInput, CapturePose, evaluate_capture
from swarm_net.patrol_dash import DashInput, patrol_dash
from swarm_net.patrol_order import OrderInput, patrol_order
from swarm_net.patrol_round_trip import RoundTripInput, evaluate_round_trip


@dataclass(frozen=True)
class StickInput:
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
class StickOutput:
    x_m: float
    y_m: float
    heading_rad: float
    applied_rad: float
    speed_mps: float
    remaining_m: float
    captured: bool
    eta_s: float
    took_new: bool


def _gate_leg(cfg, pose, target_x, target_y, home_x, home_y, radius, soc, headwind):
    leg = evaluate_capture(CaptureInput(pose, CapturePose(target_x, target_y), radius))
    home = evaluate_capture(CaptureInput(pose, CapturePose(home_x, home_y), radius))
    trip = evaluate_round_trip(
        cfg, RoundTripInput(leg.distance_m, home.distance_m, soc, headwind)
    )
    return leg, trip.decision


def patrol_stick(cfg: BatteryGateConfig, inp: StickInput) -> StickOutput:
    """Takes the new order when it fits. Otherwise keeps the old leg when that one fits."""
    pose = CapturePose(inp.x_m, inp.y_m)
    _next_leg, next_decision = _gate_leg(
        cfg,
        pose,
        inp.next_x_m,
        inp.next_y_m,
        inp.home_x_m,
        inp.home_y_m,
        inp.radius_m,
        inp.current_soc,
        inp.headwind_factor,
    )
    if next_decision == PatrolBatteryDecision.CONTINUE_PATROL:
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
        return StickOutput(
            ordered.x_m,
            ordered.y_m,
            ordered.heading_rad,
            ordered.applied_rad,
            ordered.speed_mps,
            ordered.remaining_m,
            ordered.captured,
            ordered.eta_s,
            True,
        )
    old_leg, old_decision = _gate_leg(
        cfg,
        pose,
        inp.target_x_m,
        inp.target_y_m,
        inp.home_x_m,
        inp.home_y_m,
        inp.radius_m,
        inp.current_soc,
        inp.headwind_factor,
    )
    if old_decision != PatrolBatteryDecision.CONTINUE_PATROL:
        return StickOutput(
            inp.x_m,
            inp.y_m,
            inp.heading_rad,
            0.0,
            0.0,
            old_leg.distance_m,
            old_leg.captured,
            0.0,
            False,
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
    return StickOutput(
        dashed.x_m,
        dashed.y_m,
        dashed.heading_rad,
        dashed.applied_rad,
        dashed.speed_mps,
        dashed.remaining_m,
        dashed.captured,
        dashed.eta_s,
        False,
    )
