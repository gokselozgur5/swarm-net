//! Walk and yaw only while the battery gate says the patrol can continue.

use crate::patrol_battery_gate::{BatteryGateConfig, PatrolBatteryDecision};
use crate::patrol_go::{patrol_go, GoInput};
use crate::patrol_turn::{patrol_turn, TurnInput};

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

/// Holds pose and heading unless the gate says continue. Then it walks and yaws.
pub fn patrol_sortie(cfg: &BatteryGateConfig, inp: &SortieInput) -> Result<SortieOutput, String> {
    let went = patrol_go(
        cfg,
        &GoInput {
            x_m: inp.x_m,
            y_m: inp.y_m,
            target_x_m: inp.target_x_m,
            target_y_m: inp.target_y_m,
            home_x_m: inp.home_x_m,
            home_y_m: inp.home_y_m,
            speed_mps: inp.speed_mps,
            dt_s: inp.dt_s,
            radius_m: inp.radius_m,
            current_soc: inp.current_soc,
            headwind_factor: inp.headwind_factor,
        },
    )
    .map_err(str::to_string)?;
    if went.decision != PatrolBatteryDecision::ContinuePatrol {
        return Ok(SortieOutput {
            x_m: went.x_m,
            y_m: went.y_m,
            heading_rad: inp.heading_rad,
            applied_rad: 0.0,
            decision: went.decision,
            captured: went.captured,
            distance_m: went.distance_m,
            eta_s: went.eta_s,
        });
    }
    let turned = patrol_turn(&TurnInput {
        x_m: inp.x_m,
        y_m: inp.y_m,
        target_x_m: inp.target_x_m,
        target_y_m: inp.target_y_m,
        hold_rad: inp.hold_rad,
        heading_rad: inp.heading_rad,
        max_rate_rad_s: inp.max_rate_rad_s,
        dt_s: inp.dt_s,
    })?;
    Ok(SortieOutput {
        x_m: went.x_m,
        y_m: went.y_m,
        heading_rad: turned.heading_rad,
        applied_rad: turned.applied_rad,
        decision: PatrolBatteryDecision::ContinuePatrol,
        captured: went.captured,
        distance_m: went.distance_m,
        eta_s: went.eta_s,
    })
}
