"""Hands the snapped flyx station only when that order actually finished."""

from __future__ import annotations

from dataclasses import dataclass

from swarm_net.patrol_battery_gate import BatteryGateConfig
from swarm_net.patrol_flyxest import FlyxestInput, patrol_flyxest
from swarm_net.patrol_handoff import HandoffInput, patrol_handoff
from swarm_net.patrol_sector_scorer import SectorCandidate, SectorScorerConfig


@dataclass(frozen=True)
class FlyxestedInput:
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
    fly_x_m: float
    fly_y_m: float
    flyway_x_m: float
    flyway_y_m: float
    flywort_x_m: float
    flywort_y_m: float
    flywrong_x_m: float
    flywrong_y_m: float
    flyx_x_m: float
    flyx_y_m: float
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
    fly_rate_rad_s: float
    flyway_rate_rad_s: float
    flywort_rate_rad_s: float
    flywrong_rate_rad_s: float
    flyx_rate_rad_s: float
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
    fluid_dt_s: float
    flute_dt_s: float
    fly_dt_s: float
    flying_dt_s: float
    flyover_dt_s: float
    flyway_dt_s: float
    flywire_dt_s: float
    flywolf_dt_s: float
    flywort_dt_s: float
    flywoven_dt_s: float
    flywright_dt_s: float
    flywrong_dt_s: float
    flywrung_dt_s: float
    flywrye_dt_s: float
    flyx_dt_s: float
    flyxer_dt_s: float
    flyxest_dt_s: float
    radius_m: float
    current_soc: float
    headwind_factor: float


@dataclass(frozen=True)
class FlyxestedOutput:
    x_m: float
    y_m: float
    heading_rad: float
    remaining_m: float
    flyxed: bool
    switch: bool
    sector_id: int | None
    score: float | None


def patrol_flyxested(
    gate: BatteryGateConfig,
    score: SectorScorerConfig,
    inp: FlyxestedInput,
    nxt: list[SectorCandidate],
) -> FlyxestedOutput:
    """Hand the station only when the flyxest snap actually finished that order."""
    snapped = patrol_flyxest(
        gate,
        score,
        FlyxestInput(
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
            inp.flue_x_m,
            inp.flue_y_m,
            inp.fly_x_m,
            inp.fly_y_m,
            inp.flyway_x_m,
            inp.flyway_y_m,
            inp.flywort_x_m,
            inp.flywort_y_m,
            inp.flywrong_x_m,
            inp.flywrong_y_m,
            inp.flyx_x_m,
            inp.flyx_y_m,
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
            inp.flue_rate_rad_s,
            inp.fly_rate_rad_s,
            inp.flyway_rate_rad_s,
            inp.flywort_rate_rad_s,
            inp.flywrong_rate_rad_s,
            inp.flyx_rate_rad_s,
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
            inp.flue_dt_s,
            inp.fluid_dt_s,
            inp.flute_dt_s,
            inp.fly_dt_s,
            inp.flying_dt_s,
            inp.flyover_dt_s,
            inp.flyway_dt_s,
            inp.flywire_dt_s,
            inp.flywolf_dt_s,
            inp.flywort_dt_s,
            inp.flywoven_dt_s,
            inp.flywright_dt_s,
            inp.flywrong_dt_s,
            inp.flywrung_dt_s,
            inp.flywrye_dt_s,
            inp.flyx_dt_s,
            inp.flyxer_dt_s,
            inp.flyxest_dt_s,
            inp.radius_m,
            inp.current_soc,
            inp.headwind_factor,
        ),
        nxt,
    )
    if snapped.flyxed and snapped.remaining_m == 0.0:
        handed = patrol_handoff(
            HandoffInput(
                snapped.x_m,
                snapped.y_m,
                inp.flyx_x_m,
                inp.flyx_y_m,
                inp.radius_m,
            ),
            score,
            nxt,
        )
        switch = handed.switch
        sector_id = handed.sector_id
        sector_score = handed.score
    else:
        switch = False
        sector_id = None
        sector_score = None
    return FlyxestedOutput(
        snapped.x_m,
        snapped.y_m,
        snapped.heading_rad,
        snapped.remaining_m,
        snapped.flyxed,
        switch,
        sector_id,
        sector_score,
    )
