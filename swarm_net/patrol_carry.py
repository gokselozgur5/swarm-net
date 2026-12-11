"""Closing speed of the step that left the claimed station."""

from __future__ import annotations

import math
from dataclasses import dataclass

from swarm_net.patrol_battery_gate import BatteryGateConfig
from swarm_net.patrol_closure import ClosureInput, ClosurePose, evaluate_closure
from swarm_net.patrol_onward import OnwardInput, patrol_onward
from swarm_net.patrol_sector_scorer import SectorCandidate, SectorScorerConfig


@dataclass(frozen=True)
class CarryInput:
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
    radius_m: float
    current_soc: float
    headwind_factor: float


@dataclass(frozen=True)
class CarryOutput:
    x_m: float
    y_m: float
    heading_rad: float
    applied_rad: float
    speed_mps: float
    remaining_m: float
    onward: bool
    closure_mps: float


def patrol_carry(
    gate: BatteryGateConfig,
    score: SectorScorerConfig,
    inp: CarryInput,
    nxt: list[SectorCandidate],
) -> CarryOutput:
    """Reads the closing speed of the step the onward just flew toward the next order."""
    went = patrol_onward(
        gate,
        score,
        OnwardInput(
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
            inp.radius_m,
            inp.current_soc,
            inp.headwind_factor,
        ),
        nxt,
    )
    dx_m = inp.onward_x_m - went.x_m
    dy_m = inp.onward_y_m - went.y_m
    span_m = math.hypot(dx_m, dy_m)
    if span_m == 0.0 or went.speed_mps == 0.0:
        vx_mps = 0.0
        vy_mps = 0.0
    else:
        scale = went.speed_mps / span_m
        vx_mps = dx_m * scale
        vy_mps = dy_m * scale
    closing = evaluate_closure(
        ClosureInput(
            ClosurePose(went.x_m, went.y_m),
            ClosurePose(inp.onward_x_m, inp.onward_y_m),
            vx_mps,
            vy_mps,
        )
    )
    return CarryOutput(
        went.x_m,
        went.y_m,
        went.heading_rad,
        went.applied_rad,
        went.speed_mps,
        went.remaining_m,
        went.onward,
        closing.closure_mps,
    )
