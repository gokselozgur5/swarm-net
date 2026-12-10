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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::patrol_battery_gate::BatteryGateConfig;

    fn cfg() -> BatteryGateConfig {
        BatteryGateConfig {
            min_reserve_soc: 0.20,
            emergency_soc: 0.10,
            soc_per_meter: 0.001,
        }
    }

    fn sample(next_x: f64, next_y: f64, home_y: f64, soc: f64, rate: f64) -> AcceptInput {
        AcceptInput {
            x_m: 0.0,
            y_m: 0.0,
            target_x_m: 10.0,
            target_y_m: 0.0,
            next_x_m: next_x,
            next_y_m: next_y,
            home_x_m: 0.0,
            home_y_m: home_y,
            hold_rad: 0.0,
            heading_rad: 0.2,
            max_speed_mps: 4.0,
            max_rate_rad_s: rate,
            dt_s: 2.0,
            next_dt_s: 1.0,
            radius_m: 1.0,
            current_soc: soc,
            headwind_factor: 1.0,
        }
    }

    #[test]
    fn a_continue_walks_the_new_order_from_here() {
        let out = patrol_accept(&cfg(), &sample(8.0, 10.0, 0.0, 0.80, 1.0)).unwrap();
        assert_eq!(out.decision, PatrolBatteryDecision::ContinuePatrol);
        assert!((out.x_m - 8.0).abs() < 1e-12);
        assert!((out.y_m - 4.0).abs() < 1e-12);
        assert!((out.speed_mps - 4.0).abs() < 1e-12);
        assert!((out.heading_rad - 1.0).abs() < 1e-12);
        assert!(!out.captured);
    }

    #[test]
    fn a_return_keeps_the_pose_when_the_old_leg_would_fit() {
        let out = patrol_accept(&cfg(), &sample(100.0, 0.0, 50.0, 0.30, 0.0)).unwrap();
        assert_eq!(out.decision, PatrolBatteryDecision::ReturnToCharge);
        assert!((out.x_m - 0.0).abs() < 1e-12);
        assert!((out.heading_rad - 0.2).abs() < 1e-12);
        assert!((out.applied_rad - 0.0).abs() < 1e-12);
        assert!((out.remaining_m - 100.0).abs() < 1e-12);
        assert!(!out.captured);
    }
}
