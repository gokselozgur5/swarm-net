//! A refused new order yaws toward home. A taken one keeps the walk.

use crate::patrol_accept::{patrol_accept, AcceptInput};
use crate::patrol_battery_gate::{BatteryGateConfig, PatrolBatteryDecision};
use crate::patrol_turn::{patrol_turn, TurnInput};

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

/// Walks a taken order. A refusal yaws toward home and does not walk.
pub fn patrol_decline(
    cfg: &BatteryGateConfig,
    inp: &DeclineInput,
) -> Result<DeclineOutput, String> {
    let taken = patrol_accept(
        cfg,
        &AcceptInput {
            x_m: inp.x_m,
            y_m: inp.y_m,
            target_x_m: inp.target_x_m,
            target_y_m: inp.target_y_m,
            next_x_m: inp.next_x_m,
            next_y_m: inp.next_y_m,
            home_x_m: inp.home_x_m,
            home_y_m: inp.home_y_m,
            hold_rad: inp.hold_rad,
            heading_rad: inp.heading_rad,
            max_speed_mps: inp.max_speed_mps,
            max_rate_rad_s: inp.max_rate_rad_s,
            dt_s: inp.dt_s,
            next_dt_s: inp.next_dt_s,
            radius_m: inp.radius_m,
            current_soc: inp.current_soc,
            headwind_factor: inp.headwind_factor,
        },
    )?;
    if taken.decision == PatrolBatteryDecision::ContinuePatrol {
        return Ok(DeclineOutput {
            x_m: taken.x_m,
            y_m: taken.y_m,
            heading_rad: taken.heading_rad,
            applied_rad: taken.applied_rad,
            speed_mps: taken.speed_mps,
            remaining_m: taken.remaining_m,
            captured: taken.captured,
            eta_s: taken.eta_s,
            decision: taken.decision,
        });
    }
    let turned = patrol_turn(&TurnInput {
        x_m: taken.x_m,
        y_m: taken.y_m,
        target_x_m: inp.home_x_m,
        target_y_m: inp.home_y_m,
        hold_rad: inp.hold_rad,
        heading_rad: taken.heading_rad,
        max_rate_rad_s: inp.max_rate_rad_s,
        dt_s: inp.dt_s,
    })?;
    Ok(DeclineOutput {
        x_m: taken.x_m,
        y_m: taken.y_m,
        heading_rad: turned.heading_rad,
        applied_rad: turned.applied_rad,
        speed_mps: taken.speed_mps,
        remaining_m: taken.remaining_m,
        captured: taken.captured,
        eta_s: taken.eta_s,
        decision: taken.decision,
    })
}
