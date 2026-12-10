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
