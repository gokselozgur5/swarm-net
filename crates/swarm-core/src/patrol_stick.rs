//! A refused new order keeps walking the old leg when that leg still fits.

use crate::patrol_battery_gate::{BatteryGateConfig, PatrolBatteryDecision};
use crate::patrol_capture::{evaluate_capture, CaptureInput, CaptureOutput, CapturePose};
use crate::patrol_dash::{patrol_dash, DashInput};
use crate::patrol_order::{patrol_order, OrderInput};
use crate::patrol_round_trip::{evaluate_round_trip, RoundTripInput};

/// Current pose, the old target, the new target, home, caps, and the battery reading.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StickInput {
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

/// Pose after the choice, plus whether the new order was the one that walked.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StickOutput {
    pub x_m: f64,
    pub y_m: f64,
    pub heading_rad: f64,
    pub applied_rad: f64,
    pub speed_mps: f64,
    pub remaining_m: f64,
    pub captured: bool,
    pub eta_s: f64,
    pub took_new: bool,
}

fn gate_leg(
    cfg: &BatteryGateConfig,
    pose: CapturePose,
    target_x_m: f64,
    target_y_m: f64,
    home_x_m: f64,
    home_y_m: f64,
    radius_m: f64,
    current_soc: f64,
    headwind_factor: f64,
) -> Result<(CaptureOutput, PatrolBatteryDecision), String> {
    let leg = evaluate_capture(&CaptureInput {
        pose,
        target: CapturePose {
            x_m: target_x_m,
            y_m: target_y_m,
        },
        radius_m,
    })
    .map_err(str::to_string)?;
    let home = evaluate_capture(&CaptureInput {
        pose,
        target: CapturePose {
            x_m: home_x_m,
            y_m: home_y_m,
        },
        radius_m,
    })
    .map_err(str::to_string)?;
    let trip = evaluate_round_trip(
        cfg,
        &RoundTripInput {
            leg_m: leg.distance_m,
            home_m: home.distance_m,
            current_soc,
            headwind_factor,
        },
    )
    .map_err(str::to_string)?;
    Ok((leg, trip.decision))
}

/// Takes the new order when it fits. Otherwise keeps the old leg when that one fits.
pub fn patrol_stick(cfg: &BatteryGateConfig, inp: &StickInput) -> Result<StickOutput, String> {
    let pose = CapturePose {
        x_m: inp.x_m,
        y_m: inp.y_m,
    };
    let (_next_leg, next_decision) = gate_leg(
        cfg,
        pose,
        inp.next_x_m,
        inp.next_y_m,
        inp.home_x_m,
        inp.home_y_m,
        inp.radius_m,
        inp.current_soc,
        inp.headwind_factor,
    )?;
    if next_decision == PatrolBatteryDecision::ContinuePatrol {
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
        return Ok(StickOutput {
            x_m: ordered.x_m,
            y_m: ordered.y_m,
            heading_rad: ordered.heading_rad,
            applied_rad: ordered.applied_rad,
            speed_mps: ordered.speed_mps,
            remaining_m: ordered.remaining_m,
            captured: ordered.captured,
            eta_s: ordered.eta_s,
            took_new: true,
        });
    }
    let (old_leg, old_decision) = gate_leg(
        cfg,
        pose,
        inp.target_x_m,
        inp.target_y_m,
        inp.home_x_m,
        inp.home_y_m,
        inp.radius_m,
        inp.current_soc,
        inp.headwind_factor,
    )?;
    if old_decision != PatrolBatteryDecision::ContinuePatrol {
        return Ok(StickOutput {
            x_m: inp.x_m,
            y_m: inp.y_m,
            heading_rad: inp.heading_rad,
            applied_rad: 0.0,
            speed_mps: 0.0,
            remaining_m: old_leg.distance_m,
            captured: old_leg.captured,
            eta_s: 0.0,
            took_new: false,
        });
    }
    let dashed = patrol_dash(&DashInput {
        x_m: inp.x_m,
        y_m: inp.y_m,
        target_x_m: inp.target_x_m,
        target_y_m: inp.target_y_m,
        hold_rad: inp.hold_rad,
        heading_rad: inp.heading_rad,
        max_speed_mps: inp.max_speed_mps,
        max_rate_rad_s: inp.max_rate_rad_s,
        dt_s: inp.dt_s,
        radius_m: inp.radius_m,
    })?;
    Ok(StickOutput {
        x_m: dashed.x_m,
        y_m: dashed.y_m,
        heading_rad: dashed.heading_rad,
        applied_rad: dashed.applied_rad,
        speed_mps: dashed.speed_mps,
        remaining_m: dashed.remaining_m,
        captured: dashed.captured,
        eta_s: dashed.eta_s,
        took_new: false,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cfg() -> BatteryGateConfig {
        BatteryGateConfig {
            min_reserve_soc: 0.20,
            emergency_soc: 0.10,
            soc_per_meter: 0.001,
        }
    }

    fn sample(target_x: f64, next_x: f64, next_y: f64, home_y: f64, soc: f64) -> StickInput {
        StickInput {
            x_m: 0.0,
            y_m: 0.0,
            target_x_m: target_x,
            target_y_m: 0.0,
            next_x_m: next_x,
            next_y_m: next_y,
            home_x_m: 0.0,
            home_y_m: home_y,
            hold_rad: 0.0,
            heading_rad: 0.2,
            max_speed_mps: 4.0,
            max_rate_rad_s: 1.0,
            dt_s: 2.0,
            next_dt_s: 1.0,
            radius_m: 1.0,
            current_soc: soc,
            headwind_factor: 1.0,
        }
    }

    #[test]
    fn a_fitting_new_order_is_taken() {
        let out = patrol_stick(&cfg(), &sample(10.0, 8.0, 10.0, 0.0, 0.80)).unwrap();
        assert!(out.took_new);
        assert!((out.x_m - 8.0).abs() < 1e-12);
        assert!((out.y_m - 4.0).abs() < 1e-12);
        assert!((out.heading_rad - 1.0).abs() < 1e-12);
        assert!(!out.captured);
    }

    #[test]
    fn a_refused_new_order_keeps_the_old_leg() {
        let out = patrol_stick(&cfg(), &sample(10.0, 100.0, 0.0, 50.0, 0.30)).unwrap();
        assert!(!out.took_new);
        assert!((out.x_m - 8.0).abs() < 1e-12);
        assert!((out.y_m - 0.0).abs() < 1e-12);
        assert!((out.speed_mps - 4.0).abs() < 1e-12);
        assert!((out.remaining_m - 2.0).abs() < 1e-12);
        assert!((out.heading_rad - 0.0).abs() < 1e-12);
        assert!((out.applied_rad + 0.2).abs() < 1e-12);
    }

    #[test]
    fn both_returns_hold_the_pose() {
        let out = patrol_stick(&cfg(), &sample(100.0, 80.0, 0.0, 50.0, 0.30)).unwrap();
        assert!(!out.took_new);
        assert!((out.x_m - 0.0).abs() < 1e-12);
        assert!((out.heading_rad - 0.2).abs() < 1e-12);
        assert!((out.speed_mps - 0.0).abs() < 1e-12);
        assert!((out.remaining_m - 100.0).abs() < 1e-12);
        assert!((out.applied_rad - 0.0).abs() < 1e-12);
    }
}
