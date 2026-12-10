//! Operator picture: range, closing speed, capture, and eta from the current pose.

/// Current pose, target, velocity, and the capture radius.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PictureInput {
    pub x_m: f64,
    pub y_m: f64,
    pub target_x_m: f64,
    pub target_y_m: f64,
    pub vx_mps: f64,
    pub vy_mps: f64,
    pub radius_m: f64,
}

/// What the operator sees without moving the vehicle.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PictureOutput {
    pub distance_m: f64,
    pub closure_mps: f64,
    pub captured: bool,
    pub eta_s: f64,
}
