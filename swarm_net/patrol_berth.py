"""A sector switch only when the extra step arrives on the leg it flew."""

from __future__ import annotations

from dataclasses import dataclass

from swarm_net.patrol_battery_gate import BatteryGateConfig
from swarm_net.patrol_handoff import HandoffInput, patrol_handoff
from swarm_net.patrol_press import PressInput, patrol_press
from swarm_net.patrol_sector_scorer import SectorCandidate, SectorScorerConfig


@dataclass(frozen=True)
class BerthInput:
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
    dt_s: float
    next_dt_s: float
    catch_dt_s: float
    press_dt_s: float
    radius_m: float
    current_soc: float
    headwind_factor: float


@dataclass(frozen=True)
class BerthOutput:
    x_m: float
    y_m: float
    heading_rad: float
    speed_mps: float
    remaining_m: float
    captured: bool
    took_new: bool
    switch: bool
    sector_id: int | None
    sector_score: float | None


def patrol_berth(
    gate: BatteryGateConfig,
    score: SectorScorerConfig,
    inp: BerthInput,
    nxt: list[SectorCandidate],
) -> BerthOutput:
    """Presses, then scores a handoff only when that step arrived."""
    pressed = patrol_press(
        gate,
        PressInput(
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
    )
    aim_x, aim_y = (
        (inp.next_x_m, inp.next_y_m) if pressed.took_new else (inp.target_x_m, inp.target_y_m)
    )
    if pressed.captured:
        handed = patrol_handoff(
            HandoffInput(pressed.x_m, pressed.y_m, aim_x, aim_y, inp.radius_m),
            score,
            nxt,
        )
        switch, sector_id, sector_score = handed.switch, handed.sector_id, handed.score
    else:
        switch, sector_id, sector_score = False, None, None
    return BerthOutput(
        pressed.x_m,
        pressed.y_m,
        pressed.heading_rad,
        pressed.speed_mps,
        pressed.remaining_m,
        pressed.captured,
        pressed.took_new,
        switch,
        sector_id,
        sector_score,
    )
