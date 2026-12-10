//! Yaw toward home when the battery gate ends the patrol. Otherwise keep the sortie.

use crate::patrol_battery_gate::{BatteryGateConfig, PatrolBatteryDecision};
use crate::patrol_sortie::{patrol_sortie, SortieInput};
use crate::patrol_turn::{patrol_turn, TurnInput};

/// Pose, patrol target, home, heading, motion, radius, and the battery reading.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RecallInput {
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

/// Pose and heading after the recall, plus the gate decision and the patrol measure.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RecallOutput {
    pub x_m: f64,
    pub y_m: f64,
    pub heading_rad: f64,
    pub applied_rad: f64,
    pub decision: PatrolBatteryDecision,
    pub captured: bool,
    pub distance_m: f64,
    pub eta_s: f64,
}

/// Keeps the sortie while the gate says continue. Otherwise yaws toward home in place.
pub fn patrol_recall(cfg: &BatteryGateConfig, inp: &RecallInput) -> Result<RecallOutput, String> {
    let went = patrol_sortie(
        cfg,
        &SortieInput {
            x_m: inp.x_m,
            y_m: inp.y_m,
            target_x_m: inp.target_x_m,
            target_y_m: inp.target_y_m,
            home_x_m: inp.home_x_m,
            home_y_m: inp.home_y_m,
            hold_rad: inp.hold_rad,
            heading_rad: inp.heading_rad,
            speed_mps: inp.speed_mps,
            max_rate_rad_s: inp.max_rate_rad_s,
            dt_s: inp.dt_s,
            radius_m: inp.radius_m,
            current_soc: inp.current_soc,
            headwind_factor: inp.headwind_factor,
        },
    )?;
    if went.decision == PatrolBatteryDecision::ContinuePatrol {
        return Ok(RecallOutput {
            x_m: went.x_m,
            y_m: went.y_m,
            heading_rad: went.heading_rad,
            applied_rad: went.applied_rad,
            decision: went.decision,
            captured: went.captured,
            distance_m: went.distance_m,
            eta_s: went.eta_s,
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
    Ok(RecallOutput {
        x_m: went.x_m,
        y_m: went.y_m,
        heading_rad: turned.heading_rad,
        applied_rad: turned.applied_rad,
        decision: went.decision,
        captured: went.captured,
        distance_m: went.distance_m,
        eta_s: went.eta_s,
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

    fn sample(x: f64, tx: f64, hx: f64, hy: f64, heading: f64, rate: f64, soc: f64) -> RecallInput {
        RecallInput {
            x_m: x,
            y_m: 0.0,
            target_x_m: tx,
            target_y_m: 0.0,
            home_x_m: hx,
            home_y_m: hy,
            hold_rad: 0.0,
            heading_rad: heading,
            speed_mps: 5.0,
            max_rate_rad_s: rate,
            dt_s: 1.0,
            radius_m: 1.0,
            current_soc: soc,
            headwind_factor: 1.0,
        }
    }

    #[test]
    fn continue_keeps_the_sortie() {
        let out = patrol_recall(&cfg(), &sample(2.0, 12.0, 2.0, 0.0, 0.2, 1.0, 0.80)).unwrap();
        assert_eq!(out.decision, PatrolBatteryDecision::ContinuePatrol);
        assert!((out.x_m - 7.0).abs() < 1e-12);
        assert!(!out.captured);
        assert!((out.distance_m - 5.0).abs() < 1e-12);
        assert!((out.eta_s - 1.0).abs() < 1e-12);
        assert!((out.applied_rad - -0.2).abs() < 1e-12);
        assert!((out.heading_rad - 0.0).abs() < 1e-12);
    }

    #[test]
    fn a_return_yaws_toward_home_and_stays_put() {
        let out = patrol_recall(&cfg(), &sample(0.0, 100.0, 0.0, 50.0, 0.0, 1.0, 0.30)).unwrap();
        assert_eq!(out.decision, PatrolBatteryDecision::ReturnToCharge);
        assert!((out.x_m - 0.0).abs() < 1e-12);
        assert!((out.y_m - 0.0).abs() < 1e-12);
        assert!((out.distance_m - 100.0).abs() < 1e-12);
        assert!((out.eta_s - 0.0).abs() < 1e-12);
        assert!((out.applied_rad - 1.0).abs() < 1e-12);
        assert!((out.heading_rad - 1.0).abs() < 1e-12);
    }

    #[test]
    fn a_zero_rate_on_return_is_rejected() {
        let err =
            patrol_recall(&cfg(), &sample(0.0, 100.0, 0.0, 50.0, 0.0, 0.0, 0.30)).unwrap_err();
        assert_eq!(err, "max_rate_rad_s must be finite and > 0");
    }
}
