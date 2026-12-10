//! Stride from the current pose, then glance from the pose just reached.

/// Pose, target, heading, speed, yaw cap, velocity, and capture radius.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SweepInput {
    pub x_m: f64,
    pub y_m: f64,
    pub target_x_m: f64,
    pub target_y_m: f64,
    pub hold_rad: f64,
    pub heading_rad: f64,
    pub speed_mps: f64,
    pub max_rate_rad_s: f64,
    pub dt_s: f64,
    pub vx_mps: f64,
    pub vy_mps: f64,
    pub radius_m: f64,
}

/// Pose and heading after the stride, plus what the glance sees from there.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SweepOutput {
    pub x_m: f64,
    pub y_m: f64,
    pub heading_rad: f64,
    pub applied_rad: f64,
    pub remaining_m: f64,
    pub reached: bool,
    pub distance_m: f64,
    pub closure_mps: f64,
    pub captured: bool,
    pub eta_s: f64,
    pub aim_rad: f64,
    pub error_rad: f64,
}
