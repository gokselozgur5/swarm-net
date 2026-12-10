"""An arrival yaws toward home. A shortfall keeps the heading it already has."""

from __future__ import annotations

from dataclasses import dataclass

from swarm_net.patrol_battery_gate import BatteryGateConfig
from swarm_net.patrol_dock import DockInput, patrol_dock
from swarm_net.patrol_sector_scorer import SectorCandidate, SectorScorerConfig
from swarm_net.patrol_turn import TurnInput, patrol_turn


@dataclass(frozen=True)
class QuitInput:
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
    radius_m: float
    current_soc: float
    headwind_factor: float


@dataclass(frozen=True)
class QuitOutput:
    x_m: float
    y_m: float
    heading_rad: float
    applied_rad: float
    closure_mps: float
    took_new: bool
    switch: bool


def patrol_quit(
    gate: BatteryGateConfig,
    score: SectorScorerConfig,
    inp: QuitInput,
    nxt: list[SectorCandidate],
) -> QuitOutput:
    """Docks, then yaws toward home only when that step switched."""
    docked = patrol_dock(
        gate,
        score,
        DockInput(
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
            inp.dt_s,
            inp.next_dt_s,
            inp.catch_dt_s,
            inp.press_dt_s,
            inp.radius_m,
            inp.current_soc,
            inp.headwind_factor,
        ),
        nxt,
    )
    if docked.switch:
        turned = patrol_turn(
            TurnInput(
                docked.x_m,
                docked.y_m,
                inp.home_x_m,
                inp.home_y_m,
                inp.hold_rad,
                docked.heading_rad,
                inp.quit_rate_rad_s,
                inp.quit_dt_s,
            )
        )
        heading_rad, applied_rad = turned.heading_rad, turned.applied_rad
    else:
        heading_rad, applied_rad = docked.heading_rad, 0.0
    return QuitOutput(
        docked.x_m,
        docked.y_m,
        heading_rad,
        applied_rad,
        docked.closure_mps,
        docked.took_new,
        docked.switch,
    )
