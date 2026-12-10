"""A new order leaves from the pose at home, not from the origin."""

from __future__ import annotations

from dataclasses import dataclass

from swarm_net.patrol_battery_gate import BatteryGateConfig, PatrolBatteryDecision
from swarm_net.patrol_capture import CaptureInput, CapturePose, evaluate_capture
from swarm_net.patrol_dash import DashInput, patrol_dash
from swarm_net.patrol_roost import RoostInput, patrol_roost
from swarm_net.patrol_round_trip import RoundTripInput, evaluate_round_trip
from swarm_net.patrol_sector_scorer import SectorCandidate, SectorScorerConfig


@dataclass(frozen=True)
class DepartInput:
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
    hold_rad: float
    heading_rad: float
    max_speed_mps: float
    max_rate_rad_s: float
    catch_rate_rad_s: float
    quit_rate_rad_s: float
    true_rate_rad_s: float
    steady_rate_rad_s: float
    depart_rate_rad_s: float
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
    radius_m: float
    current_soc: float
    headwind_factor: float


@dataclass(frozen=True)
class DepartOutput:
    x_m: float
    y_m: float
    heading_rad: float
    applied_rad: float
    speed_mps: float
    remaining_m: float
    departed: bool


def patrol_depart(
    gate: BatteryGateConfig,
    score: SectorScorerConfig,
    inp: DepartInput,
    nxt: list[SectorCandidate],
) -> DepartOutput:
    """Leaves home on the new order only after the station is handed and the leg fits."""
    roost = patrol_roost(
        gate,
        score,
        RoostInput(
            inp.x_m,
            inp.y_m,
            inp.target_x_m,
            inp.target_y_m,
            inp.next_x_m,
            inp.next_y_m,
            inp.home_x_m,
            inp.home_y_m,
            inp.hold_rad,
            inp.heading_rad,
            inp.max_speed_mps,
            inp.max_rate_rad_s,
            inp.catch_rate_rad_s,
            inp.quit_rate_rad_s,
            inp.true_rate_rad_s,
            inp.steady_rate_rad_s,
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
            inp.radius_m,
            inp.current_soc,
            inp.headwind_factor,
        ),
        nxt,
    )
    if not roost.switch:
        return DepartOutput(
            roost.x_m, roost.y_m, roost.heading_rad, 0.0, 0.0, roost.remaining_m, False
        )
    pose = CapturePose(roost.x_m, roost.y_m)
    leg = evaluate_capture(CaptureInput(pose, CapturePose(inp.depart_x_m, inp.depart_y_m), inp.radius_m))
    home = evaluate_capture(CaptureInput(pose, CapturePose(inp.home_x_m, inp.home_y_m), inp.radius_m))
    trip = evaluate_round_trip(
        gate,
        RoundTripInput(leg.distance_m, home.distance_m, inp.current_soc, inp.headwind_factor),
    )
    if trip.decision != PatrolBatteryDecision.CONTINUE_PATROL:
        return DepartOutput(
            roost.x_m, roost.y_m, roost.heading_rad, 0.0, 0.0, roost.remaining_m, False
        )
    dashed = patrol_dash(
        DashInput(
            roost.x_m,
            roost.y_m,
            inp.depart_x_m,
            inp.depart_y_m,
            inp.hold_rad,
            roost.heading_rad,
            inp.max_speed_mps,
            inp.depart_rate_rad_s,
            inp.depart_dt_s,
            inp.radius_m,
        )
    )
    return DepartOutput(
        dashed.x_m,
        dashed.y_m,
        dashed.heading_rad,
        dashed.applied_rad,
        dashed.speed_mps,
        dashed.remaining_m,
        True,
    )
