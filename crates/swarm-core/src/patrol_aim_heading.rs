//! Aim bearing from the vehicle's current pose to the patrol target.

/// Planar position in meters.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AimPose {
    pub x_m: f64,
    pub y_m: f64,
}

/// Current pose, target, and the bearing to hold when the pose is already there.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AimHeadingInput {
    pub pose: AimPose,
    pub target: AimPose,
    pub hold_rad: f64,
}

/// Rejects a non-finite coordinate or hold bearing.
pub fn validate_aim_heading(inp: &AimHeadingInput) -> Result<(), &'static str> {
    if !inp.pose.x_m.is_finite() || !inp.pose.y_m.is_finite() {
        return Err("pose must be finite");
    }
    if !inp.target.x_m.is_finite() || !inp.target.y_m.is_finite() {
        return Err("target must be finite");
    }
    if !inp.hold_rad.is_finite() {
        return Err("hold_rad must be finite");
    }
    Ok(())
}

/// Bearing from the current pose to the target. On the target, the hold bearing is kept.
pub fn patrol_aim_heading(inp: &AimHeadingInput) -> Result<f64, &'static str> {
    validate_aim_heading(inp)?;
    let dx = inp.target.x_m - inp.pose.x_m;
    let dy = inp.target.y_m - inp.pose.y_m;
    if dx == 0.0 && dy == 0.0 {
        return Ok(inp.hold_rad);
    }
    Ok(dy.atan2(dx))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn aim(x: f64, y: f64, tx: f64, ty: f64, hold: f64) -> AimHeadingInput {
        AimHeadingInput {
            pose: AimPose { x_m: x, y_m: y },
            target: AimPose { x_m: tx, y_m: ty },
            hold_rad: hold,
        }
    }

    #[test]
    fn bearing_is_from_the_current_pose() {
        let east = patrol_aim_heading(&aim(2.0, -3.0, 5.0, -3.0, 1.0)).unwrap();
        assert!(east.abs() < 1e-12);
        let north = patrol_aim_heading(&aim(2.0, -3.0, 2.0, 1.0, 1.0)).unwrap();
        assert!((north - std::f64::consts::FRAC_PI_2).abs() < 1e-12);
    }

    #[test]
    fn coincident_pose_keeps_the_hold() {
        let held = patrol_aim_heading(&aim(4.0, 5.0, 4.0, 5.0, -0.3)).unwrap();
        assert!((held + 0.3).abs() < 1e-12);
    }

    #[test]
    fn rejects_non_finite_pose() {
        let err = patrol_aim_heading(&aim(f64::NAN, 0.0, 1.0, 0.0, 0.0));
        assert_eq!(err, Err("pose must be finite"));
    }
}
