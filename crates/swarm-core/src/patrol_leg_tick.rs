//! One patrol tick: advance from the current pose, then report time to go.

use crate::patrol_time_to_go::{patrol_time_to_go, TimeToGoInput};
use crate::patrol_track_step::{step_patrol_track, TrackPose, TrackStepInput};

/// Current pose, aim point, speed, and time step for one composed patrol tick.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LegTickInput {
    pub pose: TrackPose,
    pub target: TrackPose,
    pub speed_mps: f64,
    pub dt_s: f64,
}

/// Pose after the step, distance left, arrival flag, and seconds remaining.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LegTickOutput {
    pub pose: TrackPose,
    pub remaining_m: f64,
    pub reached: bool,
    pub eta_s: f64,
}

/// Advances the pose, then converts the distance still left into seconds.
pub fn tick_patrol_leg(inp: &LegTickInput) -> Result<LegTickOutput, &'static str> {
    let stepped = step_patrol_track(&TrackStepInput {
        pose: inp.pose,
        target: inp.target,
        speed_mps: inp.speed_mps,
        dt_s: inp.dt_s,
    })?;
    let eta_s = patrol_time_to_go(&TimeToGoInput {
        remaining_m: stepped.remaining_m,
        speed_mps: inp.speed_mps,
    })?;
    Ok(LegTickOutput {
        pose: stepped.pose,
        remaining_m: stepped.remaining_m,
        reached: stepped.reached,
        eta_s,
    })
}
