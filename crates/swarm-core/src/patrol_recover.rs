//! Yaw toward home when the battery gate ends the run. Otherwise keep the run.

use crate::patrol_battery_gate::{BatteryGateConfig, PatrolBatteryDecision};
use crate::patrol_run::{patrol_run, RunInput};
use crate::patrol_turn::{patrol_turn, TurnInput};

/// Pose, target, home, heading, caps, radius, and the battery reading.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RecoverInput {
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

/// Pose and heading after the recover, plus the gate decision and the paced step.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RecoverOutput {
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

/// Keeps the run while the gate says continue. Otherwise yaws toward home in place.
pub fn patrol_recover(
    cfg: &BatteryGateConfig,
    inp: &RecoverInput,
) -> Result<RecoverOutput, String> {
    let went = patrol_run(
        cfg,
        &RunInput {
            x_m: inp.x_m,
            y_m: inp.y_m,
            target_x_m: inp.target_x_m,
            target_y_m: inp.target_y_m,
            home_x_m: inp.home_x_m,
            home_y_m: inp.home_y_m,
            hold_rad: inp.hold_rad,
            heading_rad: inp.heading_rad,
            max_speed_mps: inp.max_speed_mps,
            max_rate_rad_s: inp.max_rate_rad_s,
            dt_s: inp.dt_s,
            radius_m: inp.radius_m,
            current_soc: inp.current_soc,
            headwind_factor: inp.headwind_factor,
        },
    )?;
    if went.decision == PatrolBatteryDecision::ContinuePatrol {
        return Ok(RecoverOutput {
            x_m: went.x_m,
            y_m: went.y_m,
            heading_rad: went.heading_rad,
            applied_rad: went.applied_rad,
            speed_mps: went.speed_mps,
            remaining_m: went.remaining_m,
            captured: went.captured,
            eta_s: went.eta_s,
            decision: went.decision,
        });
    }
    let turned = patrol_turn(&TurnInput {
        x_m: went.x_m,
        y_m: went.y_m,
        target_x_m: inp.home_x_m,
        target_y_m: inp.home_y_m,
        hold_rad: inp.hold_rad,
        heading_rad: went.heading_rad,
        max_rate_rad_s: inp.max_rate_rad_s,
        dt_s: inp.dt_s,
    })?;
    Ok(RecoverOutput {
        x_m: went.x_m,
        y_m: went.y_m,
        heading_rad: turned.heading_rad,
        applied_rad: turned.applied_rad,
        speed_mps: went.speed_mps,
        remaining_m: went.remaining_m,
        captured: went.captured,
        eta_s: went.eta_s,
        decision: went.decision,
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
        rate: f64,
        soc: f64,
    ) -> RecoverInput {
        RecoverInput {
            x_m: 0.0,
            y_m: 0.0,
            target_x_m: tx,
            target_y_m: 0.0,
            home_x_m: 0.0,
            home_y_m: hy,
            hold_rad: 0.0,
            heading_rad: heading,
            max_speed_mps: max_speed,
            max_rate_rad_s: rate,
            dt_s: dt,
            radius_m: 1.0,
            current_soc: soc,
            headwind_factor: 1.0,
        }
    }

    #[test]
    fn continue_keeps_the_run() {
        let out = patrol_recover(&cfg(), &sample(10.0, 0.0, 0.2, 4.0, 2.0, 1.0, 0.80)).unwrap();
        assert_eq!(out.decision, PatrolBatteryDecision::ContinuePatrol);
        assert!((out.x_m - 8.0).abs() < 1e-12);
        assert!((out.speed_mps - 4.0).abs() < 1e-12);
        assert!((out.applied_rad - -0.2).abs() < 1e-12);
        assert!((out.heading_rad - 0.0).abs() < 1e-12);
    }

    #[test]
    fn a_return_yaws_toward_home_and_stays_put() {
        let out = patrol_recover(&cfg(), &sample(100.0, 50.0, 0.0, 4.0, 1.0, 1.0, 0.30)).unwrap();
        assert_eq!(out.decision, PatrolBatteryDecision::ReturnToCharge);
        assert!((out.x_m - 0.0).abs() < 1e-12);
        assert!((out.y_m - 0.0).abs() < 1e-12);
        assert!((out.speed_mps - 0.0).abs() < 1e-12);
        assert!((out.applied_rad - 1.0).abs() < 1e-12);
        assert!((out.heading_rad - 1.0).abs() < 1e-12);
    }

    #[test]
    fn a_zero_rate_on_return_is_rejected() {
        let err =
            patrol_recover(&cfg(), &sample(100.0, 50.0, 0.0, 4.0, 1.0, 0.0, 0.30)).unwrap_err();
        assert_eq!(err, "max_rate_rad_s must be finite and > 0");
    }
}
