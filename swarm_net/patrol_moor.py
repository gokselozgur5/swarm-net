"""Closing speed of the walk home from the pose a switch left."""

from __future__ import annotations

from dataclasses import dataclass

from swarm_net.patrol_battery_gate import BatteryGateConfig
from swarm_net.patrol_closure import ClosureInput, ClosurePose, evaluate_closure
from swarm_net.patrol_haul import HaulInput, patrol_haul
from swarm_net.patrol_sector_scorer import SectorCandidate, SectorScorerConfig


@dataclass(frozen=True)
class MoorInput:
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
    catch_rate_rad_s: float
    quit_rate_rad_s: float
    dt_s: float
    next_dt_s: float
    catch_dt_s: float
    press_dt_s: float
    quit_dt_s: float
    haul_dt_s: float
    radius_m: float
    current_soc: float
    headwind_factor: float


@dataclass(frozen=True)
class MoorOutput:
    x_m: float
    y_m: float
    heading_rad: float
    speed_mps: float
    remaining_m: float
    switch: bool
    closure_mps: float


def patrol_moor(
    gate: BatteryGateConfig,
    score: SectorScorerConfig,
    inp: MoorInput,
    nxt: list[SectorCandidate],
) -> MoorOutput:
    """Reads the closing speed of the step the haul just flew toward home."""
    hauled = patrol_haul(
        gate,
        score,
        HaulInput(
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
            inp.dt_s,
            inp.next_dt_s,
            inp.catch_dt_s,
            inp.press_dt_s,
            inp.quit_dt_s,
            inp.haul_dt_s,
            inp.radius_m,
            inp.current_soc,
            inp.headwind_factor,
        ),
        nxt,
    )
    if hauled.remaining_m == 0.0 or hauled.speed_mps == 0.0:
        vx_mps = 0.0
        vy_mps = 0.0
    else:
        scale = hauled.speed_mps / hauled.remaining_m
        vx_mps = (inp.home_x_m - hauled.x_m) * scale
        vy_mps = (inp.home_y_m - hauled.y_m) * scale
    closing = evaluate_closure(
        ClosureInput(
            ClosurePose(hauled.x_m, hauled.y_m),
            ClosurePose(inp.home_x_m, inp.home_y_m),
            vx_mps,
            vy_mps,
        )
    )
    return MoorOutput(
        hauled.x_m,
        hauled.y_m,
        hauled.heading_rad,
        hauled.speed_mps,
        hauled.remaining_m,
        hauled.switch,
        closing.closure_mps,
    )
