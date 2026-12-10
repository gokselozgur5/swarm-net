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

#[cfg(test)]
mod tests {
    use super::*;

    fn cap(x: f64, y: f64, tx: f64, ty: f64, radius: f64) -> CaptureInput {
        CaptureInput {
            pose: CapturePose { x_m: x, y_m: y },
            target: CapturePose { x_m: tx, y_m: ty },
            radius_m: radius,
        }
    }

    #[test]
    fn on_the_circle_is_captured_without_moving() {
        let out = evaluate_capture(&cap(1.0, -2.0, 4.0, 2.0, 5.0)).unwrap();
        assert!((out.distance_m - 5.0).abs() < 1e-12);
        assert!(out.captured);
    }

    #[test]
    fn outside_the_radius_is_not_captured() {
        let out = evaluate_capture(&cap(0.0, 0.0, 3.0, 4.0, 4.9)).unwrap();
        assert!((out.distance_m - 5.0).abs() < 1e-12);
        assert!(!out.captured);
    }

    #[test]
    fn rejects_non_positive_radius() {
        let err = evaluate_capture(&cap(0.0, 0.0, 1.0, 0.0, 0.0));
        assert_eq!(err, Err("radius_m must be finite and > 0"));
    }
}
