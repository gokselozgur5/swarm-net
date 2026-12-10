//! Hold or walk with the watch, and yaw from the pose the vehicle already has.

use crate::patrol_turn::{patrol_turn, TurnInput};
use crate::patrol_watch::{watch_patrol, WatchInput};

/// Pose, target, hold, heading, speed, yaw cap, time step, and capture radius.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EscortInput {
    pub x_m: f64,
    pub y_m: f64,
    pub target_x_m: f64,
    pub target_y_m: f64,
    pub hold_rad: f64,
    pub heading_rad: f64,
    pub speed_mps: f64,
    pub max_rate_rad_s: f64,
    pub dt_s: f64,
    pub radius_m: f64,
}

/// Pose and heading after the tick, plus range, capture, eta, and the turn taken.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EscortOutput {
    pub x_m: f64,
    pub y_m: f64,
    pub heading_rad: f64,
    pub distance_m: f64,
    pub captured: bool,
    pub eta_s: f64,
    pub aim_rad: f64,
    pub error_rad: f64,
    pub applied_rad: f64,
}

/// Watches from the current pose, then turns from that same pose and heading.
pub fn patrol_escort(inp: &EscortInput) -> Result<EscortOutput, String> {
    let watched = watch_patrol(&WatchInput {
        x_m: inp.x_m,
        y_m: inp.y_m,
        target_x_m: inp.target_x_m,
        target_y_m: inp.target_y_m,
        speed_mps: inp.speed_mps,
        dt_s: inp.dt_s,
        radius_m: inp.radius_m,
    })
    .map_err(str::to_string)?;
    let turned = patrol_turn(&TurnInput {
        x_m: inp.x_m,
        y_m: inp.y_m,
        target_x_m: inp.target_x_m,
        target_y_m: inp.target_y_m,
        hold_rad: inp.hold_rad,
        heading_rad: inp.heading_rad,
        max_rate_rad_s: inp.max_rate_rad_s,
        dt_s: inp.dt_s,
    })?;
    Ok(EscortOutput {
        x_m: watched.x_m,
        y_m: watched.y_m,
        heading_rad: turned.heading_rad,
        distance_m: watched.distance_m,
        captured: watched.captured,
        eta_s: watched.eta_s,
        aim_rad: turned.aim_rad,
        error_rad: turned.error_rad,
        applied_rad: turned.applied_rad,
    })
}
