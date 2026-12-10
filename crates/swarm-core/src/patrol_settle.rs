//! Hand off after a capturing continue. Yaw home when the gate ends the run.

use crate::patrol_battery_gate::{BatteryGateConfig, PatrolBatteryDecision};
use crate::patrol_handoff::{patrol_handoff, HandoffInput};
use crate::patrol_recover::{patrol_recover, RecoverInput};
use crate::patrol_sector_scorer::{SectorCandidate, SectorScorerConfig};

/// Pose, target, home, heading, caps, radius, and the battery reading.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SettleInput {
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

/// Recover result, plus whether the next sector takes over.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SettleOutput {
    pub x_m: f64,
    pub y_m: f64,
    pub heading_rad: f64,
    pub applied_rad: f64,
    pub speed_mps: f64,
    pub captured: bool,
    pub decision: PatrolBatteryDecision,
    pub switch: bool,
    pub sector_id: Option<u32>,
    pub score: Option<f64>,
}

/// Recovers first. Scores the next sector only after a continue that captures.
pub fn patrol_settle(
    gate: &BatteryGateConfig,
    score: &SectorScorerConfig,
    inp: &SettleInput,
    next: &[SectorCandidate],
) -> Result<SettleOutput, String> {
    let went = patrol_recover(
        gate,
        &RecoverInput {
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
    let (switch, sector_id, sector_score) =
        if went.decision == PatrolBatteryDecision::ContinuePatrol && went.captured {
            let handed = patrol_handoff(
                &HandoffInput {
                    x_m: went.x_m,
                    y_m: went.y_m,
                    target_x_m: inp.target_x_m,
                    target_y_m: inp.target_y_m,
                    radius_m: inp.radius_m,
                },
                score,
                next,
            )?;
            (handed.switch, handed.sector_id, handed.score)
        } else {
            (false, None, None)
        };
    Ok(SettleOutput {
        x_m: went.x_m,
        y_m: went.y_m,
        heading_rad: went.heading_rad,
        applied_rad: went.applied_rad,
        speed_mps: went.speed_mps,
        captured: went.captured,
        decision: went.decision,
        switch,
        sector_id,
        score: sector_score,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::patrol_battery_gate::BatteryGateConfig;
    use crate::patrol_sector_scorer::{SectorCandidate, SectorScorerConfig};

    fn gate() -> BatteryGateConfig {
        BatteryGateConfig {
            min_reserve_soc: 0.20,
            emergency_soc: 0.10,
            soc_per_meter: 0.001,
        }
    }

    fn score() -> SectorScorerConfig {
        SectorScorerConfig {
            staleness_weight: 2.0,
            priority_weight: 10.0,
            distance_penalty: 0.5,
        }
    }

    fn juicy() -> SectorCandidate {
        SectorCandidate {
            sector_id: 2,
            age_s: 10.0,
            priority: 10.0,
            distance_m: 1.0,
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
    ) -> SettleInput {
        SettleInput {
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
    fn outside_does_not_switch() {
        let out = patrol_settle(
            &gate(),
            &score(),
            &sample(10.0, 0.0, 0.2, 4.0, 2.0, 1.0, 0.80),
            &[juicy()],
        )
        .unwrap();
        assert_eq!(out.decision, PatrolBatteryDecision::ContinuePatrol);
        assert!((out.x_m - 8.0).abs() < 1e-12);
        assert!((out.heading_rad - 0.0).abs() < 1e-12);
        assert!(!out.captured);
        assert!(!out.switch);
    }

    #[test]
    fn arrival_hands_off_the_best_sector() {
        let out = patrol_settle(
            &gate(),
            &score(),
            &sample(10.0, 0.0, 0.0, 5.0, 4.0, 1.0, 0.80),
            &[juicy()],
        )
        .unwrap();
        assert!((out.x_m - 10.0).abs() < 1e-12);
        assert!(out.captured);
        assert!(out.switch);
        assert_eq!(out.sector_id, Some(2));
        assert!((out.score.unwrap() - 119.5).abs() < 1e-12);
    }

    #[test]
    fn a_return_yaws_home_and_does_not_switch() {
        let out = patrol_settle(
            &gate(),
            &score(),
            &sample(3.0, 50.0, 0.0, 4.0, 1.0, 4.0, 0.24),
            &[juicy()],
        )
        .unwrap();
        assert_eq!(out.decision, PatrolBatteryDecision::ReturnToCharge);
        assert!((out.x_m - 0.0).abs() < 1e-12);
        assert!(out.captured);
        assert!((out.heading_rad - 1.0).abs() < 1e-12);
        assert!((out.applied_rad - 1.0).abs() < 1e-12);
        assert!(!out.switch);
    }
}
