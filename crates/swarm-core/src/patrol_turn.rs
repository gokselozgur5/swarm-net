//! Aim from the current pose, then rate-limit the turn of the current heading.

use crate::patrol_steer::{patrol_steer, SteerInput};
use crate::patrol_yaw_step::{step_patrol_yaw, YawStepInput};

/// Pose, target, hold, heading, yaw-rate cap, and time step for one turn.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TurnInput {
    pub x_m: f64,
    pub y_m: f64,
    pub target_x_m: f64,
    pub target_y_m: f64,
    pub hold_rad: f64,
    pub heading_rad: f64,
    pub max_rate_rad_s: f64,
    pub dt_s: f64,
}

/// Aim, signed error, the turn applied, and the heading that results.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TurnOutput {
    pub aim_rad: f64,
    pub error_rad: f64,
    pub applied_rad: f64,
    pub heading_rad: f64,
}

/// Aims from the current pose, then advances the heading within the yaw-rate cap.
pub fn patrol_turn(inp: &TurnInput) -> Result<TurnOutput, String> {
    let steered = patrol_steer(&SteerInput {
        x_m: inp.x_m,
        y_m: inp.y_m,
        target_x_m: inp.target_x_m,
        target_y_m: inp.target_y_m,
        hold_rad: inp.hold_rad,
        heading_rad: inp.heading_rad,
    })?;
    let stepped = step_patrol_yaw(&YawStepInput {
        heading_rad: inp.heading_rad,
        error_rad: steered.error_rad,
        max_rate_rad_s: inp.max_rate_rad_s,
        dt_s: inp.dt_s,
    })?;
    Ok(TurnOutput {
        aim_rad: steered.aim_rad,
        error_rad: steered.error_rad,
        applied_rad: stepped.applied_rad,
        heading_rad: stepped.heading_rad,
    })
}
