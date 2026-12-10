//! An arrival yaws toward home. A shortfall keeps the heading it already has.

use crate::patrol_battery_gate::BatteryGateConfig;
use crate::patrol_dock::{patrol_dock, DockInput};
use crate::patrol_sector_scorer::{SectorCandidate, SectorScorerConfig};
use crate::patrol_turn::{patrol_turn, TurnInput};

/// Current pose, both targets, home, caps, and a tick for the walk, the yaw, the step, and the quit.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct QuitInput {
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
    pub dt_s: f64,
    pub next_dt_s: f64,
    pub catch_dt_s: f64,
    pub press_dt_s: f64,
    pub quit_dt_s: f64,
    pub radius_m: f64,
    pub current_soc: f64,
    pub headwind_factor: f64,
}

/// The dock result, plus the yaw toward home when that step switched.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct QuitOutput {
    pub x_m: f64,
    pub y_m: f64,
    pub heading_rad: f64,
    pub applied_rad: f64,
    pub closure_mps: f64,
    pub took_new: bool,
    pub switch: bool,
}

/// Docks, then yaws toward home only when that step switched.
pub fn patrol_quit(
    gate: &BatteryGateConfig,
    score: &SectorScorerConfig,
    inp: &QuitInput,
    next: &[SectorCandidate],
) -> Result<QuitOutput, String> {
    let docked = patrol_dock(
        gate,
        score,
        &DockInput {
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
            dt_s: inp.dt_s,
            next_dt_s: inp.next_dt_s,
            catch_dt_s: inp.catch_dt_s,
            press_dt_s: inp.press_dt_s,
            radius_m: inp.radius_m,
            current_soc: inp.current_soc,
            headwind_factor: inp.headwind_factor,
        },
        next,
    )?;
    let (heading_rad, applied_rad) = if docked.switch {
        let turned = patrol_turn(&TurnInput {
            x_m: docked.x_m,
            y_m: docked.y_m,
            target_x_m: inp.home_x_m,
            target_y_m: inp.home_y_m,
            hold_rad: inp.hold_rad,
            heading_rad: docked.heading_rad,
            max_rate_rad_s: inp.quit_rate_rad_s,
            dt_s: inp.quit_dt_s,
        })?;
        (turned.heading_rad, turned.applied_rad)
    } else {
        (docked.heading_rad, 0.0)
    };
    Ok(QuitOutput {
        x_m: docked.x_m,
        y_m: docked.y_m,
        heading_rad,
        applied_rad,
        closure_mps: docked.closure_mps,
        took_new: docked.took_new,
        switch: docked.switch,
    })
}
