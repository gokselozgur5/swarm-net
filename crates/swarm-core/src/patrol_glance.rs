//! Range, closure, and heading error from the pose the vehicle already has.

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
