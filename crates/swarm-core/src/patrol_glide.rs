//! Closing speed of the step taken after the nose caught the leg.

/// Current pose, both targets, home, caps, and a tick for the walk, the yaw, and the step.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GlideInput {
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
    pub dt_s: f64,
    pub next_dt_s: f64,
    pub catch_dt_s: f64,
    pub press_dt_s: f64,
    pub radius_m: f64,
    pub current_soc: f64,
    pub headwind_factor: f64,
}

/// The press result, plus the closing speed of the step it just flew.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GlideOutput {
    pub x_m: f64,
    pub y_m: f64,
    pub heading_rad: f64,
    pub speed_mps: f64,
    pub remaining_m: f64,
    pub captured: bool,
    pub took_new: bool,
    pub closure_mps: f64,
}
