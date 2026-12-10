//! Walk and turn from the pose and heading the vehicle already has.

/// Pose, target, hold, heading, speed, yaw-rate cap, and time step for one stride.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StrideInput {
    pub x_m: f64,
    pub y_m: f64,
    pub target_x_m: f64,
    pub target_y_m: f64,
    pub hold_rad: f64,
    pub heading_rad: f64,
    pub speed_mps: f64,
    pub max_rate_rad_s: f64,
    pub dt_s: f64,
}

/// Pose and heading after the tick, plus the aim, the error, and the turn applied.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StrideOutput {
    pub x_m: f64,
    pub y_m: f64,
    pub heading_rad: f64,
    pub remaining_m: f64,
    pub reached: bool,
    pub aim_rad: f64,
    pub error_rad: f64,
    pub applied_rad: f64,
}
