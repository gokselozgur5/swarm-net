//! Distance from the current pose to the patrol target, against a capture radius.

/// Planar position in meters.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CapturePose {
    pub x_m: f64,
    pub y_m: f64,
}

/// Current pose, target, and the radius that counts as capture.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CaptureInput {
    pub pose: CapturePose,
    pub target: CapturePose,
    pub radius_m: f64,
}

/// Distance still to the target and whether it falls inside the radius.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CaptureOutput {
    pub distance_m: f64,
    pub captured: bool,
}

/// Rejects a non-finite coordinate or a radius that is not strictly positive.
pub fn validate_capture(inp: &CaptureInput) -> Result<(), &'static str> {
    if !inp.pose.x_m.is_finite() || !inp.pose.y_m.is_finite() {
        return Err("pose must be finite");
    }
    if !inp.target.x_m.is_finite() || !inp.target.y_m.is_finite() {
        return Err("target must be finite");
    }
    if !inp.radius_m.is_finite() || inp.radius_m <= 0.0 {
        return Err("radius_m must be finite and > 0");
    }
    Ok(())
}

/// Distance from the current pose to the target. The pose itself stays put.
pub fn evaluate_capture(inp: &CaptureInput) -> Result<CaptureOutput, &'static str> {
    validate_capture(inp)?;
    let dx = inp.target.x_m - inp.pose.x_m;
    let dy = inp.target.y_m - inp.pose.y_m;
    let distance_m = dx.hypot(dy);
    Ok(CaptureOutput {
        distance_m,
        captured: distance_m <= inp.radius_m,
    })
}
