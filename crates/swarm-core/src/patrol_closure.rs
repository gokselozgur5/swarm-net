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

/// Range and closing speed. The pose stays where it is.
pub fn evaluate_closure(inp: &ClosureInput) -> Result<ClosureOutput, &'static str> {
    validate_closure(inp)?;
    let dx = inp.target.x_m - inp.pose.x_m;
    let dy = inp.target.y_m - inp.pose.y_m;
    let distance_m = dx.hypot(dy);
    if distance_m == 0.0 {
        return Ok(ClosureOutput {
            distance_m: 0.0,
            closure_mps: 0.0,
        });
    }
    let closure_mps = (inp.vx_mps * dx + inp.vy_mps * dy) / distance_m;
    Ok(ClosureOutput {
        distance_m,
        closure_mps,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample(x: f64, y: f64, tx: f64, ty: f64, vx: f64, vy: f64) -> ClosureInput {
        ClosureInput {
            pose: ClosurePose { x_m: x, y_m: y },
            target: ClosurePose { x_m: tx, y_m: ty },
            vx_mps: vx,
            vy_mps: vy,
        }
    }

    #[test]
    fn closing_speed_is_the_component_toward_the_target() {
        let out = evaluate_closure(&sample(1.0, -2.0, 11.0, -2.0, 4.0, 3.0)).unwrap();
        assert!((out.distance_m - 10.0).abs() < 1e-12);
        assert!((out.closure_mps - 4.0).abs() < 1e-12);
    }

    #[test]
    fn opening_velocity_is_negative() {
        let out = evaluate_closure(&sample(0.0, 0.0, 10.0, 0.0, -2.0, 0.0)).unwrap();
        assert!((out.closure_mps + 2.0).abs() < 1e-12);
    }

    #[test]
    fn already_there_reports_zero_without_moving() {
        let out = evaluate_closure(&sample(3.0, 4.0, 3.0, 4.0, 5.0, -1.0)).unwrap();
        assert_eq!(out.distance_m, 0.0);
        assert_eq!(out.closure_mps, 0.0);
    }

    #[test]
    fn rejects_non_finite_velocity() {
        let err = evaluate_closure(&sample(0.0, 0.0, 1.0, 0.0, f64::NAN, 0.0));
        assert_eq!(err, Err("velocity must be finite"));
    }
}
