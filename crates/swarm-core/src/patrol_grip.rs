//! Yaw toward home only when neither the new order nor the old leg can be walked.

use crate::patrol_battery_gate::BatteryGateConfig;
use crate::patrol_stick::{patrol_stick, StickInput};
use crate::patrol_turn::{patrol_turn, TurnInput};

/// Current pose, both targets, home, caps, and the battery reading.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GripInput {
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

/// The stick result, with a home yaw only when nothing was walked.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GripOutput {
    pub x_m: f64,
    pub y_m: f64,
    pub heading_rad: f64,
    pub applied_rad: f64,
    pub speed_mps: f64,
    pub remaining_m: f64,
    pub captured: bool,
    pub eta_s: f64,
    pub took_new: bool,
}

/// Keeps a walked heading. Yaws toward home only when nothing was walked.
pub fn patrol_grip(cfg: &BatteryGateConfig, inp: &GripInput) -> Result<GripOutput, String> {
    let stuck = patrol_stick(
        cfg,
        &StickInput {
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
    let held = !stuck.took_new && stuck.speed_mps == 0.0 && !stuck.captured;
    if !held {
        return Ok(GripOutput {
            x_m: stuck.x_m,
            y_m: stuck.y_m,
            heading_rad: stuck.heading_rad,
            applied_rad: stuck.applied_rad,
            speed_mps: stuck.speed_mps,
            remaining_m: stuck.remaining_m,
            captured: stuck.captured,
            eta_s: stuck.eta_s,
            took_new: stuck.took_new,
        });
    }
    let turned = patrol_turn(&TurnInput {
        x_m: stuck.x_m,
        y_m: stuck.y_m,
        target_x_m: inp.home_x_m,
        target_y_m: inp.home_y_m,
        hold_rad: inp.hold_rad,
        heading_rad: stuck.heading_rad,
        max_rate_rad_s: inp.max_rate_rad_s,
        dt_s: inp.dt_s,
    })?;
    Ok(GripOutput {
        x_m: stuck.x_m,
        y_m: stuck.y_m,
        heading_rad: turned.heading_rad,
        applied_rad: turned.applied_rad,
        speed_mps: stuck.speed_mps,
        remaining_m: stuck.remaining_m,
        captured: stuck.captured,
        eta_s: stuck.eta_s,
        took_new: stuck.took_new,
    })
}
