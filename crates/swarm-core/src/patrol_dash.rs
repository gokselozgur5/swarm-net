//! Pace one step from the pose the vehicle already has.

/// Pose, target, heading, speed cap, yaw cap, time step, and capture radius.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DashInput {
    pub x_m: f64,
    pub y_m: f64,
    pub target_x_m: f64,
    pub target_y_m: f64,
    pub hold_rad: f64,
    pub heading_rad: f64,
    pub max_speed_mps: f64,
    pub max_rate_rad_s: f64,
    pub dt_s: f64,
    pub radius_m: f64,
}

/// Pose and heading after the paced step, plus the speed that was used.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DashOutput {
    pub x_m: f64,
    pub y_m: f64,
    pub heading_rad: f64,
    pub applied_rad: f64,
    pub speed_mps: f64,
    pub remaining_m: f64,
    pub reached: bool,
    pub captured: bool,
    pub eta_s: f64,
}
