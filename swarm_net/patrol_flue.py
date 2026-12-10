"""The next order leaves from the station just handed, not from the origin."""

from __future__ import annotations

from dataclasses import dataclass

from swarm_net.patrol_battery_gate import BatteryGateConfig, PatrolBatteryDecision
from swarm_net.patrol_capture import CaptureInput, CapturePose, evaluate_capture
from swarm_net.patrol_dash import DashInput, patrol_dash
from swarm_net.patrol_flow import FlowInput, FlowOutput, patrol_flow
from swarm_net.patrol_round_trip import RoundTripInput, evaluate_round_trip
from swarm_net.patrol_sector_scorer import SectorCandidate, SectorScorerConfig


@dataclass(frozen=True)
class FlueInput:
    x_m: float
    y_m: float
    target_x_m: float
    target_y_m: float
    next_x_m: float
    next_y_m: float
    home_x_m: float
    home_y_m: float
    depart_x_m: float
    depart_y_m: float
    onward_x_m: float
    onward_y_m: float
    fire_x_m: float
    fire_y_m: float
    flip_x_m: float
    flip_y_m: float
    flue_x_m: float
    flue_y_m: float
    hold_rad: float
    heading_rad: float
    max_speed_mps: float
    max_rate_rad_s: float
    catch_rate_rad_s: float
    quit_rate_rad_s: float
    true_rate_rad_s: float
    steady_rate_rad_s: float
    depart_rate_rad_s: float
    bear_rate_rad_s: float
    onward_rate_rad_s: float
    fire_rate_rad_s: float
    flip_rate_rad_s: float
    flue_rate_rad_s: float
    dt_s: float
    next_dt_s: float
    catch_dt_s: float
    press_dt_s: float
    quit_dt_s: float
    haul_dt_s: float
    true_dt_s: float
    inch_dt_s: float
    steady_dt_s: float
    nest_dt_s: float
    depart_dt_s: float
    bear_dt_s: float
    push_dt_s: float
    alight_dt_s: float
    onward_dt_s: float
    extend_dt_s: float
    fetch_dt_s: float
    fire_dt_s: float
    flash_dt_s: float
    flick_dt_s: float
    flip_dt_s: float
    flock_dt_s: float
    flop_dt_s: float
    flue_dt_s: float
    radius_m: float
    current_soc: float
    headwind_factor: float


@dataclass(frozen=True)
class FlueOutput:
    x_m: float
    y_m: float
    heading_rad: float
    applied_rad: float
    speed_mps: float
    remaining_m: float
    flued: bool


def _stay(flowed: FlowOutput) -> FlueOutput:
    return FlueOutput(
        flowed.x_m,
        flowed.y_m,
        flowed.heading_rad,
        0.0,
        0.0,
        flowed.remaining_m,
        False,
    )


def patrol_flue(
    gate: BatteryGateConfig,
    score: SectorScorerConfig,
    inp: FlueInput,
    nxt: list[SectorCandidate],
) -> FlueOutput:
    """Leaves the handed station only when the next leg still fits."""
    flowed = patrol_flow(
        gate,
        score,
        FlowInput(
            inp.x_m,
            inp.y_m,
            inp.target_x_m,
            inp.target_y_m,
            inp.next_x_m,
            inp.next_y_m,
            inp.home_x_m,
            inp.home_y_m,
            inp.depart_x_m,
            inp.depart_y_m,
            inp.onward_x_m,
            inp.onward_y_m,
            inp.fire_x_m,
            inp.fire_y_m,
            inp.flip_x_m,
            inp.flip_y_m,
            inp.hold_rad,
            inp.heading_rad,
            inp.max_speed_mps,
            inp.max_rate_rad_s,
            inp.catch_rate_rad_s,
            inp.quit_rate_rad_s,
            inp.true_rate_rad_s,
            inp.steady_rate_rad_s,
            inp.depart_rate_rad_s,
            inp.bear_rate_rad_s,
            inp.onward_rate_rad_s,
            inp.fire_rate_rad_s,
            inp.flip_rate_rad_s,
            inp.dt_s,
            inp.next_dt_s,
            inp.catch_dt_s,
            inp.press_dt_s,
            inp.quit_dt_s,
            inp.haul_dt_s,
            inp.true_dt_s,
            inp.inch_dt_s,
            inp.steady_dt_s,
            inp.nest_dt_s,
            inp.depart_dt_s,
            inp.bear_dt_s,
            inp.push_dt_s,
            inp.alight_dt_s,
            inp.onward_dt_s,
            inp.extend_dt_s,
            inp.fetch_dt_s,
            inp.fire_dt_s,
            inp.flash_dt_s,
            inp.flick_dt_s,
            inp.flip_dt_s,
            inp.flock_dt_s,
            inp.flop_dt_s,
            inp.radius_m,
            inp.current_soc,
            inp.headwind_factor,
        ),
        nxt,
    )
    if not flowed.switch:
        return _stay(flowed)
    pose = CapturePose(flowed.x_m, flowed.y_m)
    leg = evaluate_capture(CaptureInput(pose, CapturePose(inp.flue_x_m, inp.flue_y_m), inp.radius_m))
    home = evaluate_capture(CaptureInput(pose, CapturePose(inp.home_x_m, inp.home_y_m), inp.radius_m))
    trip = evaluate_round_trip(
        gate,
        RoundTripInput(leg.distance_m, home.distance_m, inp.current_soc, inp.headwind_factor),
    )
    if trip.decision != PatrolBatteryDecision.CONTINUE_PATROL:
        return _stay(flowed)
    dashed = patrol_dash(
        DashInput(
            flowed.x_m,
            flowed.y_m,
            inp.flue_x_m,
            inp.flue_y_m,
            inp.hold_rad,
            flowed.heading_rad,
            inp.max_speed_mps,
            inp.flue_rate_rad_s,
            inp.flue_dt_s,
            inp.radius_m,
        )
    )
    return FlueOutput(
        dashed.x_m,
        dashed.y_m,
        dashed.heading_rad,
        dashed.applied_rad,
        dashed.speed_mps,
        dashed.remaining_m,
        True,
    )

