//! The nose catches the homeward track after the body has already walked.

use crate::patrol_battery_gate::BatteryGateConfig;
use crate::patrol_moor::{patrol_moor, MoorInput};
use crate::patrol_sector_scorer::{SectorCandidate, SectorScorerConfig};
use crate::patrol_turn::{patrol_turn, TurnInput};

/// Current pose, both targets, home, caps, and a tick for each earlier step plus the nose.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TrueInput {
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
    pub dt_s: f64,
    pub next_dt_s: f64,
    pub catch_dt_s: f64,
    pub press_dt_s: f64,
    pub quit_dt_s: f64,
    pub haul_dt_s: f64,
    pub true_dt_s: f64,
    pub radius_m: f64,
    pub current_soc: f64,
    pub headwind_factor: f64,
}

/// The moor result, plus the turn that brings the nose onto the homeward track.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TrueOutput {
    pub x_m: f64,
    pub y_m: f64,
    pub heading_rad: f64,
    pub applied_rad: f64,
    pub speed_mps: f64,
    pub remaining_m: f64,
    pub switch: bool,
    pub closure_mps: f64,
}

/// Turns the nose toward home only while the homeward walk is still short.
pub fn patrol_true(
    gate: &BatteryGateConfig,
    score: &SectorScorerConfig,
    inp: &TrueInput,
    next: &[SectorCandidate],
) -> Result<TrueOutput, String> {
    let moored = patrol_moor(
        gate,
        score,
        &MoorInput {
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
            dt_s: inp.dt_s,
            next_dt_s: inp.next_dt_s,
            catch_dt_s: inp.catch_dt_s,
            press_dt_s: inp.press_dt_s,
            quit_dt_s: inp.quit_dt_s,
            haul_dt_s: inp.haul_dt_s,
            radius_m: inp.radius_m,
            current_soc: inp.current_soc,
            headwind_factor: inp.headwind_factor,
        },
        next,
    )?;
    let (heading_rad, applied_rad) = if moored.speed_mps > 0.0 && moored.remaining_m > 0.0 {
        let turned = patrol_turn(&TurnInput {
            x_m: moored.x_m,
            y_m: moored.y_m,
            target_x_m: inp.home_x_m,
            target_y_m: inp.home_y_m,
            hold_rad: inp.hold_rad,
            heading_rad: moored.heading_rad,
            max_rate_rad_s: inp.true_rate_rad_s,
            dt_s: inp.true_dt_s,
        })?;
        (turned.heading_rad, turned.applied_rad)
    } else {
        (moored.heading_rad, 0.0)
    };
    Ok(TrueOutput {
        x_m: moored.x_m,
        y_m: moored.y_m,
        heading_rad,
        applied_rad,
        speed_mps: moored.speed_mps,
        remaining_m: moored.remaining_m,
        switch: moored.switch,
        closure_mps: moored.closure_mps,
    })
}
