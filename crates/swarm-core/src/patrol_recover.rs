//! Yaw toward home when the battery gate ends the run. Otherwise keep the run.

use crate::patrol_battery_gate::{BatteryGateConfig, PatrolBatteryDecision};
use crate::patrol_run::{patrol_run, RunInput};
use crate::patrol_turn::{patrol_turn, TurnInput};

/// Pose, target, home, heading, caps, radius, and the battery reading.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RecoverInput {
    pub x_m: f64,
    pub y_m: f64,
    pub target_x_m: f64,
    pub target_y_m: f64,
    pub home_x_m: f64,
    pub home_y_m: f64,
    pub hold_rad: f64,
    pub heading_rad: f64,
    pub max_speed_mps: f64,
    pub max_rate_rad_s: f64,
    pub dt_s: f64,
    pub radius_m: f64,
    pub current_soc: f64,
    pub headwind_factor: f64,
}

/// Pose and heading after the recover, plus the gate decision and the paced step.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RecoverOutput {
    pub x_m: f64,
    pub y_m: f64,
    pub heading_rad: f64,
    pub applied_rad: f64,
    pub speed_mps: f64,
    pub remaining_m: f64,
    pub captured: bool,
    pub eta_s: f64,
    pub decision: PatrolBatteryDecision,
}

/// Keeps the run while the gate says continue. Otherwise yaws toward home in place.
pub fn patrol_recover(
    cfg: &BatteryGateConfig,
    inp: &RecoverInput,
) -> Result<RecoverOutput, String> {
    let went = patrol_run(
        cfg,
        &RunInput {
            x_m: inp.x_m,
            y_m: inp.y_m,
            target_x_m: inp.target_x_m,
            target_y_m: inp.target_y_m,
            home_x_m: inp.home_x_m,
            home_y_m: inp.home_y_m,
            hold_rad: inp.hold_rad,
            heading_rad: inp.heading_rad,
            max_speed_mps: inp.max_speed_mps,
            max_rate_rad_s: inp.max_rate_rad_s,
            dt_s: inp.dt_s,
            radius_m: inp.radius_m,
            current_soc: inp.current_soc,
            headwind_factor: inp.headwind_factor,
        },
    )?;
    if went.decision == PatrolBatteryDecision::ContinuePatrol {
        return Ok(RecoverOutput {
            x_m: went.x_m,
            y_m: went.y_m,
            heading_rad: went.heading_rad,
            applied_rad: went.applied_rad,
            speed_mps: went.speed_mps,
            remaining_m: went.remaining_m,
            captured: went.captured,
            eta_s: went.eta_s,
            decision: went.decision,
        });
    }
    let turned = patrol_turn(&TurnInput {
        x_m: went.x_m,
        y_m: went.y_m,
        target_x_m: inp.home_x_m,
        target_y_m: inp.home_y_m,
        hold_rad: inp.hold_rad,
        heading_rad: went.heading_rad,
        max_rate_rad_s: inp.max_rate_rad_s,
        dt_s: inp.dt_s,
    })?;
    Ok(RecoverOutput {
        x_m: went.x_m,
        y_m: went.y_m,
        heading_rad: turned.heading_rad,
        applied_rad: turned.applied_rad,
        speed_mps: went.speed_mps,
        remaining_m: went.remaining_m,
        captured: went.captured,
        eta_s: went.eta_s,
        decision: went.decision,
    })
}
