//! Hand off only after a continue that captures.

use crate::patrol_battery_gate::PatrolBatteryDecision;

/// Pose, target, home, heading, caps, radius, and the battery reading.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RelayInput {
    pub x_m: f64,
    pub y_m: f64,
    pub target_x_m: f64,
    pub target_y_m: f64,
    pub home_x_m: f64,
    pub home_y_m: f64,
    pub hold_rad: f64,
    pub heading_rad: f64,
    pub max_speed_mps: f64,
    pub max_rate_rad_s: f64,
    pub dt_s: f64,
    pub radius_m: f64,
    pub current_soc: f64,
    pub headwind_factor: f64,
}

/// Run result, plus whether the next sector takes over.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RelayOutput {
    pub x_m: f64,
    pub y_m: f64,
    pub heading_rad: f64,
    pub speed_mps: f64,
    pub remaining_m: f64,
    pub captured: bool,
    pub eta_s: f64,
    pub decision: PatrolBatteryDecision,
    pub switch: bool,
    pub sector_id: Option<u32>,
    pub score: Option<f64>,
}
