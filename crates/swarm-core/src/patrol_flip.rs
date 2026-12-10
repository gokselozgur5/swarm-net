//! The next order leaves from the station just flung, not from the origin.

use crate::patrol_battery_gate::BatteryGateConfig;
use crate::patrol_sector_scorer::{SectorCandidate, SectorScorerConfig};

/// Current pose, the orders already flown, the next order, caps, and a tick for each step.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FlipInput {
    pub x_m: f64,
    pub y_m: f64,
    pub target_x_m: f64,
    pub target_y_m: f64,
    pub next_x_m: f64,
    pub next_y_m: f64,
    pub home_x_m: f64,
    pub home_y_m: f64,
    pub depart_x_m: f64,
    pub depart_y_m: f64,
    pub onward_x_m: f64,
    pub onward_y_m: f64,
    pub fire_x_m: f64,
    pub fire_y_m: f64,
    pub flip_x_m: f64,
    pub flip_y_m: f64,
    pub hold_rad: f64,
    pub heading_rad: f64,
    pub max_speed_mps: f64,
    pub max_rate_rad_s: f64,
    pub catch_rate_rad_s: f64,
    pub quit_rate_rad_s: f64,
    pub true_rate_rad_s: f64,
    pub steady_rate_rad_s: f64,
    pub depart_rate_rad_s: f64,
    pub bear_rate_rad_s: f64,
    pub onward_rate_rad_s: f64,
    pub fire_rate_rad_s: f64,
    pub flip_rate_rad_s: f64,
    pub dt_s: f64,
    pub next_dt_s: f64,
    pub catch_dt_s: f64,
    pub press_dt_s: f64,
    pub quit_dt_s: f64,
    pub haul_dt_s: f64,
    pub true_dt_s: f64,
    pub inch_dt_s: f64,
    pub steady_dt_s: f64,
    pub nest_dt_s: f64,
    pub depart_dt_s: f64,
    pub bear_dt_s: f64,
    pub push_dt_s: f64,
    pub alight_dt_s: f64,
    pub onward_dt_s: f64,
    pub extend_dt_s: f64,
    pub fetch_dt_s: f64,
    pub fire_dt_s: f64,
    pub flash_dt_s: f64,
    pub flick_dt_s: f64,
    pub flip_dt_s: f64,
    pub radius_m: f64,
    pub current_soc: f64,
    pub headwind_factor: f64,
}

/// The pose after the first step of the order that left the flung station.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FlipOutput {
    pub x_m: f64,
    pub y_m: f64,
    pub heading_rad: f64,
    pub applied_rad: f64,
    pub speed_mps: f64,
    pub remaining_m: f64,
    pub flipped: bool,
}
