//! Walk and yaw only while the battery gate says the patrol can continue.

use crate::patrol_battery_gate::PatrolBatteryDecision;

/// Pose, target, home, heading, motion, radius, and the battery reading.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SortieInput {
    pub x_m: f64,
    pub y_m: f64,
    pub target_x_m: f64,
    pub target_y_m: f64,
    pub home_x_m: f64,
    pub home_y_m: f64,
    pub hold_rad: f64,
    pub heading_rad: f64,
    pub speed_mps: f64,
    pub max_rate_rad_s: f64,
    pub dt_s: f64,
    pub radius_m: f64,
    pub current_soc: f64,
    pub headwind_factor: f64,
}

/// Pose and heading after the gate, plus the decision and what the walk measured.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SortieOutput {
    pub x_m: f64,
    pub y_m: f64,
    pub heading_rad: f64,
    pub applied_rad: f64,
    pub decision: PatrolBatteryDecision,
    pub captured: bool,
    pub distance_m: f64,
    pub eta_s: f64,
}
