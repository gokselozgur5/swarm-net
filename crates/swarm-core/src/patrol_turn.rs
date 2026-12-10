//! Aim from the current pose, then rate-limit the turn of the current heading.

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
