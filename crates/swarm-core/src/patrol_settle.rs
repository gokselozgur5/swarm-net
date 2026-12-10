//! Hand off after a capturing continue. Yaw home when the gate ends the run.

use crate::patrol_battery_gate::PatrolBatteryDecision;

/// Pose, target, home, heading, caps, radius, and the battery reading.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SettleInput {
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

/// Recover result, plus whether the next sector takes over.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SettleOutput {
    pub x_m: f64,
    pub y_m: f64,
    pub heading_rad: f64,
    pub applied_rad: f64,
    pub speed_mps: f64,
    pub captured: bool,
    pub decision: PatrolBatteryDecision,
    pub switch: bool,
    pub sector_id: Option<u32>,
    pub score: Option<f64>,
}
