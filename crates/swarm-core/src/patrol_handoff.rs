//! Next sector only after the vehicle is inside the capture radius.

use crate::patrol_capture::{evaluate_capture, CaptureInput, CapturePose};
use crate::patrol_sector_scorer::{select_best, SectorCandidate, SectorScorerConfig};

/// Current pose, the target being worked, and the capture radius.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HandoffInput {
    pub x_m: f64,
    pub y_m: f64,
    pub target_x_m: f64,
    pub target_y_m: f64,
    pub radius_m: f64,
}

/// Whether to leave the current target, and the chosen sector if so.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HandoffOutput {
    pub switch: bool,
    pub sector_id: Option<u32>,
    pub score: Option<f64>,
}

/// Stays on the current target until capture. Then scores the supplied candidates.
pub fn patrol_handoff(
    inp: &HandoffInput,
    cfg: &SectorScorerConfig,
    next: &[SectorCandidate],
) -> Result<HandoffOutput, String> {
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
    })
    .map_err(str::to_string)?;
    if !here.captured {
        return Ok(HandoffOutput {
            switch: false,
            sector_id: None,
            score: None,
        });
    }
    match select_best(cfg, next)? {
        None => Ok(HandoffOutput {
            switch: false,
            sector_id: None,
            score: None,
        }),
        Some(best) => Ok(HandoffOutput {
            switch: true,
            sector_id: Some(best.sector_id),
            score: Some(best.score),
        }),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cfg() -> SectorScorerConfig {
        SectorScorerConfig {
            staleness_weight: 2.0,
            priority_weight: 10.0,
            distance_penalty: 0.5,
        }
    }

    fn here(tx: f64, radius: f64) -> HandoffInput {
        HandoffInput {
            x_m: 0.0,
            y_m: 0.0,
            target_x_m: tx,
            target_y_m: 0.0,
            radius_m: radius,
        }
    }

    fn next_sector() -> SectorCandidate {
        SectorCandidate {
            sector_id: 2,
            age_s: 10.0,
            priority: 10.0,
            distance_m: 1.0,
        }
    }

    #[test]
    fn outside_does_not_switch() {
        let out = patrol_handoff(&here(10.0, 1.0), &cfg(), &[next_sector()]).unwrap();
        assert!(!out.switch);
        assert_eq!(out.sector_id, None);
    }

    #[test]
    fn capture_picks_the_scored_sector() {
        let out = patrol_handoff(&here(3.0, 4.0), &cfg(), &[next_sector()]).unwrap();
        assert!(out.switch);
        assert_eq!(out.sector_id, Some(2));
        assert!((out.score.unwrap() - 119.5).abs() < 1e-12);
    }

    #[test]
    fn capture_with_no_candidate_stays() {
        let out = patrol_handoff(&here(3.0, 4.0), &cfg(), &[]).unwrap();
        assert!(!out.switch);
    }
}
