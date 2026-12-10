//! Hand the patrol off only after the sweep captures.

use crate::patrol_handoff::{patrol_handoff, HandoffInput};
use crate::patrol_sector_scorer::{SectorCandidate, SectorScorerConfig};
use crate::patrol_sweep::{patrol_sweep, SweepInput};

/// Pose, target, heading, motion, velocity, and the capture radius.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CommitInput {
    pub x_m: f64,
    pub y_m: f64,
    pub target_x_m: f64,
    pub target_y_m: f64,
    pub hold_rad: f64,
    pub heading_rad: f64,
    pub speed_mps: f64,
    pub max_rate_rad_s: f64,
    pub dt_s: f64,
    pub vx_mps: f64,
    pub vy_mps: f64,
    pub radius_m: f64,
}

/// Sweep result, plus whether the next sector takes over.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CommitOutput {
    pub x_m: f64,
    pub y_m: f64,
    pub heading_rad: f64,
    pub applied_rad: f64,
    pub remaining_m: f64,
    pub reached: bool,
    pub distance_m: f64,
    pub closure_mps: f64,
    pub captured: bool,
    pub eta_s: f64,
    pub switch: bool,
    pub sector_id: Option<u32>,
    pub score: Option<f64>,
}

/// Sweeps from the current pose. Scores the next sector only if that step captures.
pub fn patrol_commit(
    score: &SectorScorerConfig,
    inp: &CommitInput,
    next: &[SectorCandidate],
) -> Result<CommitOutput, String> {
    let swept = patrol_sweep(&SweepInput {
        x_m: inp.x_m,
        y_m: inp.y_m,
        target_x_m: inp.target_x_m,
        target_y_m: inp.target_y_m,
        hold_rad: inp.hold_rad,
        heading_rad: inp.heading_rad,
        speed_mps: inp.speed_mps,
        max_rate_rad_s: inp.max_rate_rad_s,
        dt_s: inp.dt_s,
        vx_mps: inp.vx_mps,
        vy_mps: inp.vy_mps,
        radius_m: inp.radius_m,
    })?;
    let (switch, sector_id, sector_score) = if swept.captured {
        let handed = patrol_handoff(
            &HandoffInput {
                x_m: swept.x_m,
                y_m: swept.y_m,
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
    Ok(CommitOutput {
        x_m: swept.x_m,
        y_m: swept.y_m,
        heading_rad: swept.heading_rad,
        applied_rad: swept.applied_rad,
        remaining_m: swept.remaining_m,
        reached: swept.reached,
        distance_m: swept.distance_m,
        closure_mps: swept.closure_mps,
        captured: swept.captured,
        eta_s: swept.eta_s,
        switch,
        sector_id,
        score: sector_score,
    })
}
