//! Hand the patrol off only after the sweep captures.

/// Pose, target, heading, motion, velocity, and the capture radius.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CommitInput {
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

/// Sweep result, plus whether the next sector takes over.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CommitOutput {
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
    pub switch: bool,
    pub sector_id: Option<u32>,
    pub score: Option<f64>,
}
