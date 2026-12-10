//! Heading error from the vehicle's current heading to the aim from its pose.

/// Current pose, target, hold bearing, and the heading the vehicle already has.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SteerInput {
    pub x_m: f64,
    pub y_m: f64,
    pub target_x_m: f64,
    pub target_y_m: f64,
    pub hold_rad: f64,
    pub heading_rad: f64,
}

/// Aim bearing and the signed turn still required, both in radians.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SteerOutput {
    pub aim_rad: f64,
    pub error_rad: f64,
}
