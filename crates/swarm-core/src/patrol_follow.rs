//! Closing speed toward the order that replaced the current one.

/// Current pose and target, the replacement target, and one tick for each.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FollowInput {
    pub x_m: f64,
    pub y_m: f64,
    pub target_x_m: f64,
    pub target_y_m: f64,
    pub next_x_m: f64,
    pub next_y_m: f64,
    pub hold_rad: f64,
    pub heading_rad: f64,
    pub max_speed_mps: f64,
    pub max_rate_rad_s: f64,
    pub dt_s: f64,
    pub next_dt_s: f64,
    pub radius_m: f64,
}

/// The new order's first tick, plus the closing speed toward that order.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FollowOutput {
    pub x_m: f64,
    pub y_m: f64,
    pub heading_rad: f64,
    pub speed_mps: f64,
    pub remaining_m: f64,
    pub captured: bool,
    pub eta_s: f64,
    pub closure_mps: f64,
}
