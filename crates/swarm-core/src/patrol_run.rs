//! Dash only while the battery gate says the patrol can continue.

use crate::patrol_battery_gate::{BatteryGateConfig, PatrolBatteryDecision};
use crate::patrol_capture::{evaluate_capture, CaptureInput, CapturePose};
use crate::patrol_dash::{patrol_dash, DashInput};
use crate::patrol_round_trip::{evaluate_round_trip, RoundTripInput};

/// Pose, target, home, heading, caps, radius, and the battery reading.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RunInput {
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

/// Pose and heading after the gate, plus the decision and the paced step.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RunOutput {
    pub x_m: f64,
    pub y_m: f64,
    pub heading_rad: f64,
    pub applied_rad: f64,
    pub speed_mps: f64,
    pub remaining_m: f64,
    pub reached: bool,
    pub captured: bool,
    pub eta_s: f64,
    pub decision: PatrolBatteryDecision,
}

/// Holds pose and heading unless the gate says continue. Then it dashes.
pub fn patrol_run(cfg: &BatteryGateConfig, inp: &RunInput) -> Result<RunOutput, String> {
    let pose = CapturePose {
        x_m: inp.x_m,
        y_m: inp.y_m,
    };
    let leg = evaluate_capture(&CaptureInput {
        pose,
        target: CapturePose {
            x_m: inp.target_x_m,
            y_m: inp.target_y_m,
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
        return Ok(RunOutput {
            x_m: inp.x_m,
            y_m: inp.y_m,
            heading_rad: inp.heading_rad,
            applied_rad: 0.0,
            speed_mps: 0.0,
            remaining_m: leg.distance_m,
            reached: leg.distance_m == 0.0,
            captured: leg.captured,
            eta_s: 0.0,
            decision: trip.decision,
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
    Ok(RunOutput {
        x_m: dashed.x_m,
        y_m: dashed.y_m,
        heading_rad: dashed.heading_rad,
        applied_rad: dashed.applied_rad,
        speed_mps: dashed.speed_mps,
        remaining_m: dashed.remaining_m,
        reached: dashed.reached,
        captured: dashed.captured,
        eta_s: dashed.eta_s,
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

    fn sample(
        tx: f64,
        hy: f64,
        heading: f64,
        max_speed: f64,
        dt: f64,
        radius: f64,
        soc: f64,
    ) -> RunInput {
        RunInput {
            x_m: 0.0,
            y_m: 0.0,
            target_x_m: tx,
            target_y_m: 0.0,
            home_x_m: 0.0,
            home_y_m: hy,
            hold_rad: 0.0,
            heading_rad: heading,
            max_speed_mps: max_speed,
            max_rate_rad_s: 1.0,
            dt_s: dt,
            radius_m: radius,
            current_soc: soc,
            headwind_factor: 1.0,
        }
    }

    #[test]
    fn continue_dashes_at_the_paced_speed() {
        let out = patrol_run(&cfg(), &sample(10.0, 0.0, 0.2, 4.0, 2.0, 1.0, 0.80)).unwrap();
        assert_eq!(out.decision, PatrolBatteryDecision::ContinuePatrol);
        assert!((out.speed_mps - 4.0).abs() < 1e-12);
        assert!((out.x_m - 8.0).abs() < 1e-12);
        assert!((out.remaining_m - 2.0).abs() < 1e-12);
        assert!((out.heading_rad - 0.0).abs() < 1e-12);
    }

    #[test]
    fn a_return_holds_the_pose_and_the_heading() {
        let out = patrol_run(&cfg(), &sample(100.0, 50.0, 0.2, 4.0, 1.0, 1.0, 0.30)).unwrap();
        assert_eq!(out.decision, PatrolBatteryDecision::ReturnToCharge);
        assert!((out.x_m - 0.0).abs() < 1e-12);
        assert!((out.speed_mps - 0.0).abs() < 1e-12);
        assert!((out.remaining_m - 100.0).abs() < 1e-12);
        assert!((out.eta_s - 0.0).abs() < 1e-12);
        assert!((out.heading_rad - 0.2).abs() < 1e-12);
        assert!((out.applied_rad - 0.0).abs() < 1e-12);
    }
}
