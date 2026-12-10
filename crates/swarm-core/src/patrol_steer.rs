//! Heading error from the vehicle's current heading to the aim from its pose.

use crate::angle_wrap_math::shortest_diff;
use crate::patrol_aim_heading::{patrol_aim_heading, AimHeadingInput, AimPose};

/// Current pose, target, hold bearing, and the heading the vehicle already has.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SteerInput {
    pub x_m: f64,
    pub y_m: f64,
    pub target_x_m: f64,
    pub target_y_m: f64,
    pub hold_rad: f64,
    pub heading_rad: f64,
}

/// Aim bearing and the signed turn still required, both in radians.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SteerOutput {
    pub aim_rad: f64,
    pub error_rad: f64,
}

/// Aim from the current pose, then the shortest turn from the current heading.
pub fn patrol_steer(inp: &SteerInput) -> Result<SteerOutput, String> {
    let aim_rad = patrol_aim_heading(&AimHeadingInput {
        pose: AimPose {
            x_m: inp.x_m,
            y_m: inp.y_m,
        },
        target: AimPose {
            x_m: inp.target_x_m,
            y_m: inp.target_y_m,
        },
        hold_rad: inp.hold_rad,
    })
    .map_err(str::to_string)?;
    let error_rad = shortest_diff(inp.heading_rad, aim_rad).map_err(|err| err.to_string())?;
    Ok(SteerOutput { aim_rad, error_rad })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn steer(x: f64, y: f64, tx: f64, ty: f64, hold: f64, heading: f64) -> SteerInput {
        SteerInput {
            x_m: x,
            y_m: y,
            target_x_m: tx,
            target_y_m: ty,
            hold_rad: hold,
            heading_rad: heading,
        }
    }

    #[test]
    fn error_is_the_short_turn_from_the_current_heading() {
        let out = patrol_steer(&steer(0.0, 0.0, 10.0, 0.0, 1.0, 0.1)).unwrap();
        assert!(out.aim_rad.abs() < 1e-12);
        assert!((out.error_rad + 0.1).abs() < 1e-12);
    }

    #[test]
    fn north_of_a_nonzero_pose() {
        let out = patrol_steer(&steer(2.0, -3.0, 2.0, 1.0, 0.0, 0.0)).unwrap();
        assert!((out.aim_rad - std::f64::consts::FRAC_PI_2).abs() < 1e-12);
        assert!((out.error_rad - std::f64::consts::FRAC_PI_2).abs() < 1e-12);
    }

    #[test]
    fn on_target_the_hold_is_the_aim() {
        let out = patrol_steer(&steer(4.0, 5.0, 4.0, 5.0, -0.3, 0.0)).unwrap();
        assert!((out.aim_rad + 0.3).abs() < 1e-12);
        assert!((out.error_rad + 0.3).abs() < 1e-12);
    }

    #[test]
    fn rejects_a_non_finite_heading() {
        let err = patrol_steer(&steer(0.0, 0.0, 1.0, 0.0, 0.0, f64::NAN));
        assert_eq!(err, Err("angle input must be finite".to_string()));
    }
}
