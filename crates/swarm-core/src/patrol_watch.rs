//! Hold inside the capture radius. Otherwise step the leg and measure again.

/// Current pose, aim point, speed, time step, and capture radius.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WatchInput {
    pub x_m: f64,
    pub y_m: f64,
    pub target_x_m: f64,
    pub target_y_m: f64,
    pub speed_mps: f64,
    pub dt_s: f64,
    pub radius_m: f64,
}

/// Pose after the watch, range to the target, capture flag, and seconds left.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WatchOutput {
    pub x_m: f64,
    pub y_m: f64,
    pub distance_m: f64,
    pub captured: bool,
    pub eta_s: f64,
}
