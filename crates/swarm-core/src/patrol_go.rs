//! Walk the patrol leg only when the round trip still fits the battery gate.

use crate::patrol_battery_gate::PatrolBatteryDecision;

/// Current pose, target, home, motion, radius, and the battery reading.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GoInput {
    pub x_m: f64,
    pub y_m: f64,
    pub target_x_m: f64,
    pub target_y_m: f64,
    pub home_x_m: f64,
    pub home_y_m: f64,
    pub speed_mps: f64,
    pub dt_s: f64,
    pub radius_m: f64,
    pub current_soc: f64,
    pub headwind_factor: f64,
}

/// Pose after the decision, the gate decision, and what the watch measured.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GoOutput {
    pub x_m: f64,
    pub y_m: f64,
    pub decision: PatrolBatteryDecision,
    pub captured: bool,
    pub distance_m: f64,
    pub eta_s: f64,
}
