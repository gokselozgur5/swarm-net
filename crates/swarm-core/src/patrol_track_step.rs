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

/// Moves from the current pose toward the target by `speed_mps * dt_s` meters.
///
/// The pose is left unchanged when speed is zero. The step stops on the target
/// instead of crossing it. A new target does not move the stored pose by itself.
pub fn step_patrol_track(inp: &TrackStepInput) -> Result<TrackStepOutput, &'static str> {
    validate_track_step(inp)?;
    let dx = inp.target.x_m - inp.pose.x_m;
    let dy = inp.target.y_m - inp.pose.y_m;
    let distance_m = dx.hypot(dy);
    let travel_m = inp.speed_mps * inp.dt_s;
    if distance_m <= travel_m {
        return Ok(TrackStepOutput {
            pose: inp.target,
            remaining_m: 0.0,
            reached: true,
        });
    }
    let scale = travel_m / distance_m;
    Ok(TrackStepOutput {
        pose: TrackPose {
            x_m: inp.pose.x_m + dx * scale,
            y_m: inp.pose.y_m + dy * scale,
        },
        remaining_m: distance_m - travel_m,
        reached: false,
    })
}
