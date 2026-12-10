//! One patrol tick: advance from the current pose, then report time to go.

use crate::patrol_track_step::TrackPose;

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
