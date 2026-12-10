//! Signed heading still required to face the leg that was just walked.

/// Current pose, the old target, the new target, home, caps, and the battery reading.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SlipInput {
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
    pub radius_m: f64,
    pub current_soc: f64,
    pub headwind_factor: f64,
}

/// The draft result, plus the signed heading still short of that leg.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SlipOutput {
    pub x_m: f64,
    pub y_m: f64,
    pub heading_rad: f64,
    pub speed_mps: f64,
    pub remaining_m: f64,
    pub captured: bool,
    pub took_new: bool,
    pub closure_mps: f64,
    pub slip_rad: f64,
}
