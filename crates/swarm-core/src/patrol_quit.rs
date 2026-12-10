//! An arrival yaws toward home. A shortfall keeps the heading it already has.

/// Current pose, both targets, home, caps, and a tick for the walk, the yaw, the step, and the quit.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct QuitInput {
    pub x_m: f64,
    pub y_m: f64,
    pub target_x_m: f64,
    pub target_y_m: f64,
    pub next_x_m: f64,
    pub next_y_m: f64,
    pub home_x_m: f64,
    pub home_y_m: f64,
    pub hold_rad: f64,
    pub heading_rad: f64,
    pub max_speed_mps: f64,
    pub max_rate_rad_s: f64,
    pub catch_rate_rad_s: f64,
    pub quit_rate_rad_s: f64,
    pub dt_s: f64,
    pub next_dt_s: f64,
    pub catch_dt_s: f64,
    pub press_dt_s: f64,
    pub quit_dt_s: f64,
    pub radius_m: f64,
    pub current_soc: f64,
    pub headwind_factor: f64,
}

/// The dock result, plus the yaw toward home when that step switched.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct QuitOutput {
    pub x_m: f64,
    pub y_m: f64,
    pub heading_rad: f64,
    pub applied_rad: f64,
    pub closure_mps: f64,
    pub took_new: bool,
    pub switch: bool,
}
