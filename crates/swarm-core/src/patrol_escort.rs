//! Hold or walk with the watch, and yaw from the pose the vehicle already has.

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
