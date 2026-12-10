//! A refused new order yaws toward home. A taken one keeps the walk.

use crate::patrol_battery_gate::PatrolBatteryDecision;

/// Current pose, both targets, home, caps, and the battery reading.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DeclineInput {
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

/// Pose after the gate, plus the yaw a refusal adds toward home.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DeclineOutput {
    pub x_m: f64,
    pub y_m: f64,
    pub heading_rad: f64,
    pub applied_rad: f64,
    pub speed_mps: f64,
    pub remaining_m: f64,
    pub captured: bool,
    pub eta_s: f64,
    pub decision: PatrolBatteryDecision,
}
