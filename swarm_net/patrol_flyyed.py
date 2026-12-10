"""Closing speed of the step that left the handed station."""

from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class FlyyedInput:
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
    flyy_x_m: float
    flyy_y_m: float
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
    flyy_rate_rad_s: float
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
    flyy_dt_s: float
    radius_m: float
    current_soc: float
    headwind_factor: float


@dataclass(frozen=True)
class FlyyedOutput:
    x_m: float
    y_m: float
    heading_rad: float
    applied_rad: float
    speed_mps: float
    remaining_m: float
    flyyed: bool
    closure_mps: float
