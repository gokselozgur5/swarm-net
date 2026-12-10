//! The nose catches home again after the body has taken the extra step.

use crate::patrol_battery_gate::BatteryGateConfig;
use crate::patrol_creep::{patrol_creep, CreepInput};
use crate::patrol_sector_scorer::{SectorCandidate, SectorScorerConfig};
use crate::patrol_turn::{patrol_turn, TurnInput};

/// Current pose, both targets, home, caps, and a tick for each earlier step plus the nose.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SteadyInput {
    pub x_m: f64,
    pub y_m: f64,
    pub target_x_m: f64,
    pub target_y_m: f64,
    pub next_x_m: f64,
    pub next_y_m: f64,
    pub home_x_m: f64,
    pub home_y_m: f64,
    pub hold_rad: f64,
    pub heading_rad: f64,
    pub max_speed_mps: f64,
    pub max_rate_rad_s: f64,
    pub catch_rate_rad_s: f64,
    pub quit_rate_rad_s: f64,
    pub true_rate_rad_s: f64,
    pub steady_rate_rad_s: f64,
    pub dt_s: f64,
    pub next_dt_s: f64,
    pub catch_dt_s: f64,
    pub press_dt_s: f64,
    pub quit_dt_s: f64,
    pub haul_dt_s: f64,
    pub true_dt_s: f64,
    pub inch_dt_s: f64,
    pub steady_dt_s: f64,
    pub radius_m: f64,
    pub current_soc: f64,
    pub headwind_factor: f64,
}

/// The creep result, plus the turn that brings the nose back onto home.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SteadyOutput {
    pub x_m: f64,
    pub y_m: f64,
    pub heading_rad: f64,
    pub applied_rad: f64,
    pub speed_mps: f64,
    pub remaining_m: f64,
    pub switch: bool,
    pub closure_mps: f64,
}

/// Turns the nose toward home only while the extra step is still short.
pub fn patrol_steady(
    gate: &BatteryGateConfig,
    score: &SectorScorerConfig,
    inp: &SteadyInput,
    next: &[SectorCandidate],
) -> Result<SteadyOutput, String> {
    let crept = patrol_creep(
        gate,
        score,
        &CreepInput {
            x_m: inp.x_m,
            y_m: inp.y_m,
            target_x_m: inp.target_x_m,
            target_y_m: inp.target_y_m,
            next_x_m: inp.next_x_m,
            next_y_m: inp.next_y_m,
            home_x_m: inp.home_x_m,
            home_y_m: inp.home_y_m,
            hold_rad: inp.hold_rad,
            heading_rad: inp.heading_rad,
            max_speed_mps: inp.max_speed_mps,
            max_rate_rad_s: inp.max_rate_rad_s,
            catch_rate_rad_s: inp.catch_rate_rad_s,
            quit_rate_rad_s: inp.quit_rate_rad_s,
            true_rate_rad_s: inp.true_rate_rad_s,
            dt_s: inp.dt_s,
            next_dt_s: inp.next_dt_s,
            catch_dt_s: inp.catch_dt_s,
            press_dt_s: inp.press_dt_s,
            quit_dt_s: inp.quit_dt_s,
            haul_dt_s: inp.haul_dt_s,
            true_dt_s: inp.true_dt_s,
            inch_dt_s: inp.inch_dt_s,
            radius_m: inp.radius_m,
            current_soc: inp.current_soc,
            headwind_factor: inp.headwind_factor,
        },
        next,
    )?;
    let (heading_rad, applied_rad) = if crept.speed_mps > 0.0 && crept.remaining_m > 0.0 {
        let turned = patrol_turn(&TurnInput {
            x_m: crept.x_m,
            y_m: crept.y_m,
            target_x_m: inp.home_x_m,
            target_y_m: inp.home_y_m,
            hold_rad: inp.hold_rad,
            heading_rad: crept.heading_rad,
            max_rate_rad_s: inp.steady_rate_rad_s,
            dt_s: inp.steady_dt_s,
        })?;
        (turned.heading_rad, turned.applied_rad)
    } else {
        (crept.heading_rad, 0.0)
    };
    Ok(SteadyOutput {
        x_m: crept.x_m,
        y_m: crept.y_m,
        heading_rad,
        applied_rad,
        speed_mps: crept.speed_mps,
        remaining_m: crept.remaining_m,
        switch: crept.switch,
        closure_mps: crept.closure_mps,
    })
}
