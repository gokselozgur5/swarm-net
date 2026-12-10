//! Read the glance, then yaw in place from the heading the vehicle already has.

use crate::patrol_glance::{patrol_glance, GlanceInput};
use crate::patrol_yaw_step::{step_patrol_yaw, YawStepInput};

/// Pose, target, velocity, heading, hold, radius, yaw cap, and time step.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LookInput {
    pub x_m: f64,
    pub y_m: f64,
    pub target_x_m: f64,
    pub target_y_m: f64,
    pub vx_mps: f64,
    pub vy_mps: f64,
    pub heading_rad: f64,
    pub hold_rad: f64,
    pub radius_m: f64,
    pub max_rate_rad_s: f64,
    pub dt_s: f64,
}

/// The glance, plus the heading after the limited turn.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LookOutput {
    pub distance_m: f64,
    pub closure_mps: f64,
    pub captured: bool,
    pub eta_s: f64,
    pub aim_rad: f64,
    pub error_rad: f64,
    pub applied_rad: f64,
    pub heading_rad: f64,
}

/// Glances from the current pose, then turns the current heading toward that aim.
pub fn patrol_look(inp: &LookInput) -> Result<LookOutput, String> {
    let seen = patrol_glance(&GlanceInput {
        x_m: inp.x_m,
        y_m: inp.y_m,
        target_x_m: inp.target_x_m,
        target_y_m: inp.target_y_m,
        vx_mps: inp.vx_mps,
        vy_mps: inp.vy_mps,
        heading_rad: inp.heading_rad,
        hold_rad: inp.hold_rad,
        radius_m: inp.radius_m,
    })?;
    let stepped = step_patrol_yaw(&YawStepInput {
        heading_rad: inp.heading_rad,
        error_rad: seen.error_rad,
        max_rate_rad_s: inp.max_rate_rad_s,
        dt_s: inp.dt_s,
    })?;
    Ok(LookOutput {
        distance_m: seen.distance_m,
        closure_mps: seen.closure_mps,
        captured: seen.captured,
        eta_s: seen.eta_s,
        aim_rad: seen.aim_rad,
        error_rad: seen.error_rad,
        applied_rad: stepped.applied_rad,
        heading_rad: stepped.heading_rad,
    })
}
