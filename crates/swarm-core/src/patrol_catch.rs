//! The next tick yaws the remaining slip. The pose does not move.

/// Current pose, both targets, home, caps, the walk ticks, and the yaw tick.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CatchInput {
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
    pub dt_s: f64,
    pub next_dt_s: f64,
    pub catch_dt_s: f64,
    pub radius_m: f64,
    pub current_soc: f64,
    pub headwind_factor: f64,
}

/// Pose left by the slip, plus the yaw that ate the remaining slip.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CatchOutput {
    pub x_m: f64,
    pub y_m: f64,
    pub heading_rad: f64,
    pub applied_rad: f64,
    pub speed_mps: f64,
    pub remaining_m: f64,
    pub took_new: bool,
    pub closure_mps: f64,
    pub slip_rad: f64,
}
