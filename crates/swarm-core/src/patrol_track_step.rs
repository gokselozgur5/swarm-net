//! Advance a patrol track from the vehicle's current position toward a target.

/// Planar position in meters. The step starts here and does not snap to the origin.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TrackPose {
    pub x_m: f64,
    pub y_m: f64,
}

/// Current pose, aim point, speed, and time step for one patrol track update.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TrackStepInput {
    pub pose: TrackPose,
    pub target: TrackPose,
    pub speed_mps: f64,
    pub dt_s: f64,
}

/// Pose after the step, distance still to the target, and whether the target was reached.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TrackStepOutput {
    pub pose: TrackPose,
    pub remaining_m: f64,
    pub reached: bool,
}

/// Rejects non-finite coordinates and a non-positive time step.
pub fn validate_track_step(inp: &TrackStepInput) -> Result<(), &'static str> {
    if !inp.pose.x_m.is_finite() {
        return Err("pose.x_m must be finite");
    }
    if !inp.pose.y_m.is_finite() {
        return Err("pose.y_m must be finite");
    }
    if !inp.target.x_m.is_finite() {
        return Err("target.x_m must be finite");
    }
    if !inp.target.y_m.is_finite() {
        return Err("target.y_m must be finite");
    }
    if !inp.speed_mps.is_finite() || inp.speed_mps < 0.0 {
        return Err("speed_mps must be finite and >= 0");
    }
    if !inp.dt_s.is_finite() || inp.dt_s <= 0.0 {
        return Err("dt_s must be finite and > 0");
    }
    Ok(())
}
