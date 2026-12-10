//! Closing speed from the vehicle's current pose toward the patrol target.

/// Planar position in meters.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ClosurePose {
    pub x_m: f64,
    pub y_m: f64,
}

/// Current pose, target, and planar velocity.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ClosureInput {
    pub pose: ClosurePose,
    pub target: ClosurePose,
    pub vx_mps: f64,
    pub vy_mps: f64,
}

/// Range to the target and the component of velocity toward it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ClosureOutput {
    pub distance_m: f64,
    pub closure_mps: f64,
}

/// Rejects a non-finite coordinate or velocity component.
pub fn validate_closure(inp: &ClosureInput) -> Result<(), &'static str> {
    if !inp.pose.x_m.is_finite() || !inp.pose.y_m.is_finite() {
        return Err("pose must be finite");
    }
    if !inp.target.x_m.is_finite() || !inp.target.y_m.is_finite() {
        return Err("target must be finite");
    }
    if !inp.vx_mps.is_finite() || !inp.vy_mps.is_finite() {
        return Err("velocity must be finite");
    }
    Ok(())
}
