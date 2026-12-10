//! Signed heading still required to face the leg that was just walked.

use crate::patrol_battery_gate::BatteryGateConfig;
use crate::patrol_draft::{patrol_draft, DraftInput};
use crate::patrol_steer::{patrol_steer, SteerInput};

/// Current pose, the old target, the new target, home, caps, and the battery reading.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SlipInput {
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
    pub dt_s: f64,
    pub next_dt_s: f64,
    pub radius_m: f64,
    pub current_soc: f64,
    pub headwind_factor: f64,
}

/// The draft result, plus the signed heading still short of that leg.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SlipOutput {
    pub x_m: f64,
    pub y_m: f64,
    pub heading_rad: f64,
    pub speed_mps: f64,
    pub remaining_m: f64,
    pub captured: bool,
    pub took_new: bool,
    pub closure_mps: f64,
    pub slip_rad: f64,
}

/// Reads the walked leg, then the heading still short of that leg.
pub fn patrol_slip(cfg: &BatteryGateConfig, inp: &SlipInput) -> Result<SlipOutput, String> {
    let drafted = patrol_draft(
        cfg,
        &DraftInput {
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
            dt_s: inp.dt_s,
            next_dt_s: inp.next_dt_s,
            radius_m: inp.radius_m,
            current_soc: inp.current_soc,
            headwind_factor: inp.headwind_factor,
        },
    )?;
    let (aim_x, aim_y) = if drafted.took_new {
        (inp.next_x_m, inp.next_y_m)
    } else {
        (inp.target_x_m, inp.target_y_m)
    };
    let slip_rad = if drafted.remaining_m == 0.0 {
        0.0
    } else {
        patrol_steer(&SteerInput {
            x_m: drafted.x_m,
            y_m: drafted.y_m,
            target_x_m: aim_x,
            target_y_m: aim_y,
            hold_rad: inp.hold_rad,
            heading_rad: drafted.heading_rad,
        })?
        .error_rad
    };
    Ok(SlipOutput {
        x_m: drafted.x_m,
        y_m: drafted.y_m,
        heading_rad: drafted.heading_rad,
        speed_mps: drafted.speed_mps,
        remaining_m: drafted.remaining_m,
        captured: drafted.captured,
        took_new: drafted.took_new,
        closure_mps: drafted.closure_mps,
        slip_rad,
    })
}
