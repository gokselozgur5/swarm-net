//! A new order is walked only while the battery gate says continue.

use crate::patrol_battery_gate::{BatteryGateConfig, PatrolBatteryDecision};
use crate::patrol_capture::{evaluate_capture, CaptureInput, CapturePose};
use crate::patrol_order::{patrol_order, OrderInput};
use crate::patrol_round_trip::{evaluate_round_trip, RoundTripInput};

/// Current pose, both targets, home, caps, and the battery reading.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AcceptInput {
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

/// Pose after the gate, plus the decision on the new order.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AcceptOutput {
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

/// Holds unless the new order's round trip says continue. Then it walks that order.
pub fn patrol_accept(cfg: &BatteryGateConfig, inp: &AcceptInput) -> Result<AcceptOutput, String> {
    let pose = CapturePose {
        x_m: inp.x_m,
        y_m: inp.y_m,
    };
    let leg = evaluate_capture(&CaptureInput {
        pose,
        target: CapturePose {
            x_m: inp.next_x_m,
            y_m: inp.next_y_m,
        },
        radius_m: inp.radius_m,
    })
    .map_err(str::to_string)?;
    let home = evaluate_capture(&CaptureInput {
        pose,
        target: CapturePose {
            x_m: inp.home_x_m,
            y_m: inp.home_y_m,
        },
        radius_m: inp.radius_m,
    })
    .map_err(str::to_string)?;
    let trip = evaluate_round_trip(
        cfg,
        &RoundTripInput {
            leg_m: leg.distance_m,
            home_m: home.distance_m,
            current_soc: inp.current_soc,
            headwind_factor: inp.headwind_factor,
        },
    )
    .map_err(str::to_string)?;
    if trip.decision != PatrolBatteryDecision::ContinuePatrol {
        return Ok(AcceptOutput {
            x_m: inp.x_m,
            y_m: inp.y_m,
            heading_rad: inp.heading_rad,
            applied_rad: 0.0,
            speed_mps: 0.0,
            remaining_m: leg.distance_m,
            captured: leg.captured,
            eta_s: 0.0,
            decision: trip.decision,
        });
    }
    let ordered = patrol_order(&OrderInput {
        x_m: inp.x_m,
        y_m: inp.y_m,
        target_x_m: inp.target_x_m,
        target_y_m: inp.target_y_m,
        next_x_m: inp.next_x_m,
        next_y_m: inp.next_y_m,
        hold_rad: inp.hold_rad,
        heading_rad: inp.heading_rad,
        max_speed_mps: inp.max_speed_mps,
        max_rate_rad_s: inp.max_rate_rad_s,
        dt_s: inp.dt_s,
        next_dt_s: inp.next_dt_s,
        radius_m: inp.radius_m,
    })?;
    Ok(AcceptOutput {
        x_m: ordered.x_m,
        y_m: ordered.y_m,
        heading_rad: ordered.heading_rad,
        applied_rad: ordered.applied_rad,
        speed_mps: ordered.speed_mps,
        remaining_m: ordered.remaining_m,
        captured: ordered.captured,
        eta_s: ordered.eta_s,
        decision: PatrolBatteryDecision::ContinuePatrol,
    })
}
