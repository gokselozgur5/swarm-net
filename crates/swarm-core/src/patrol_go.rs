//! Walk the patrol leg only when the round trip still fits the battery gate.

use crate::patrol_battery_gate::{BatteryGateConfig, PatrolBatteryDecision};
use crate::patrol_capture::{evaluate_capture, CaptureInput, CapturePose};
use crate::patrol_round_trip::{evaluate_round_trip, RoundTripInput};
use crate::patrol_watch::{watch_patrol, WatchInput};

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

/// Holds the pose unless the round trip says continue. Then the watch may step.
pub fn patrol_go(cfg: &BatteryGateConfig, inp: &GoInput) -> Result<GoOutput, &'static str> {
    let here = evaluate_capture(&CaptureInput {
        pose: CapturePose {
            x_m: inp.x_m,
            y_m: inp.y_m,
        },
        target: CapturePose {
            x_m: inp.target_x_m,
            y_m: inp.target_y_m,
        },
        radius_m: inp.radius_m,
    })?;
    let home_m = (inp.home_x_m - inp.x_m).hypot(inp.home_y_m - inp.y_m);
    let trip = evaluate_round_trip(
        cfg,
        &RoundTripInput {
            leg_m: here.distance_m,
            home_m,
            current_soc: inp.current_soc,
            headwind_factor: inp.headwind_factor,
        },
    )?;
    if trip.decision != PatrolBatteryDecision::ContinuePatrol {
        return Ok(GoOutput {
            x_m: inp.x_m,
            y_m: inp.y_m,
            decision: trip.decision,
            captured: here.captured,
            distance_m: here.distance_m,
            eta_s: 0.0,
        });
    }
    let watched = watch_patrol(&WatchInput {
        x_m: inp.x_m,
        y_m: inp.y_m,
        target_x_m: inp.target_x_m,
        target_y_m: inp.target_y_m,
        speed_mps: inp.speed_mps,
        dt_s: inp.dt_s,
        radius_m: inp.radius_m,
    })?;
    Ok(GoOutput {
        x_m: watched.x_m,
        y_m: watched.y_m,
        decision: PatrolBatteryDecision::ContinuePatrol,
        captured: watched.captured,
        distance_m: watched.distance_m,
        eta_s: watched.eta_s,
    })
}
