//! The old station yields only when the new order was refused and that station is in hand.

/// Current pose, both targets, home, caps, and the battery reading.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct YieldInput {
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

/// The grip result, plus a sector switch only from a refused order's old station.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct YieldOutput {
    pub x_m: f64,
    pub y_m: f64,
    pub heading_rad: f64,
    pub applied_rad: f64,
    pub speed_mps: f64,
    pub remaining_m: f64,
    pub captured: bool,
    pub eta_s: f64,
    pub took_new: bool,
    pub switch: bool,
    pub sector_id: Option<u32>,
    pub sector_score: Option<f64>,
}
