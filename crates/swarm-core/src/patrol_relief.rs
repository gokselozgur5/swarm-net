//! Hand the patrol to the next sector only after a continue that captures.

use crate::patrol_battery_gate::{BatteryGateConfig, PatrolBatteryDecision};
use crate::patrol_handoff::{patrol_handoff, HandoffInput};
use crate::patrol_recall::{patrol_recall, RecallInput};
use crate::patrol_sector_scorer::{SectorCandidate, SectorScorerConfig};

/// Pose, patrol target, home, heading, motion, radius, and the battery reading.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ReliefInput {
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

/// Recall result, plus whether the next sector takes over.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ReliefOutput {
    pub x_m: f64,
    pub y_m: f64,
    pub heading_rad: f64,
    pub applied_rad: f64,
    pub decision: PatrolBatteryDecision,
    pub captured: bool,
    pub distance_m: f64,
    pub eta_s: f64,
    pub switch: bool,
    pub sector_id: Option<u32>,
    pub score: Option<f64>,
}

/// Recalls first. Scores the next sector only after a continue that captures.
pub fn patrol_relief(
    gate: &BatteryGateConfig,
    score: &SectorScorerConfig,
    inp: &ReliefInput,
    next: &[SectorCandidate],
) -> Result<ReliefOutput, String> {
    let went = patrol_recall(
        gate,
        &RecallInput {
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
    let (switch, sector_id, sector_score) =
        if went.decision == PatrolBatteryDecision::ContinuePatrol {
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
    Ok(ReliefOutput {
        x_m: went.x_m,
        y_m: went.y_m,
        heading_rad: went.heading_rad,
        applied_rad: went.applied_rad,
        decision: went.decision,
        captured: went.captured,
        distance_m: went.distance_m,
        eta_s: went.eta_s,
        switch,
        sector_id,
        score: sector_score,
    })
}
