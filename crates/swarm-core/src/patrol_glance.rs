//! Range, closure, and heading error from the pose the vehicle already has.

use crate::patrol_picture::{patrol_picture, PictureInput};
use crate::patrol_steer::{patrol_steer, SteerInput};

/// Pose, target, velocity, heading, hold, and the capture radius.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GlanceInput {
    pub x_m: f64,
    pub y_m: f64,
    pub target_x_m: f64,
    pub target_y_m: f64,
    pub vx_mps: f64,
    pub vy_mps: f64,
    pub heading_rad: f64,
    pub hold_rad: f64,
    pub radius_m: f64,
}

/// What the operator sees, including the aim and the signed heading error.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GlanceOutput {
    pub distance_m: f64,
    pub closure_mps: f64,
    pub captured: bool,
    pub eta_s: f64,
    pub aim_rad: f64,
    pub error_rad: f64,
}

/// Reads the picture and the heading error. The pose is not moved.
pub fn patrol_glance(inp: &GlanceInput) -> Result<GlanceOutput, String> {
    let seen = patrol_picture(&PictureInput {
        x_m: inp.x_m,
        y_m: inp.y_m,
        target_x_m: inp.target_x_m,
        target_y_m: inp.target_y_m,
        vx_mps: inp.vx_mps,
        vy_mps: inp.vy_mps,
        radius_m: inp.radius_m,
    })
    .map_err(str::to_string)?;
    let steered = patrol_steer(&SteerInput {
        x_m: inp.x_m,
        y_m: inp.y_m,
        target_x_m: inp.target_x_m,
        target_y_m: inp.target_y_m,
        hold_rad: inp.hold_rad,
        heading_rad: inp.heading_rad,
    })?;
    Ok(GlanceOutput {
        distance_m: seen.distance_m,
        closure_mps: seen.closure_mps,
        captured: seen.captured,
        eta_s: seen.eta_s,
        aim_rad: steered.aim_rad,
        error_rad: steered.error_rad,
    })
}
