//! Read the glance, then yaw in place from the heading the vehicle already has.

use crate::patrol_glance::{patrol_glance, GlanceInput};
use crate::patrol_yaw_step::{step_patrol_yaw, YawStepInput};

/// Pose, target, velocity, heading, hold, radius, yaw cap, and time step.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LookInput {
    pub x_m: f64,
    pub y_m: f64,
    pub target_x_m: f64,
    pub target_y_m: f64,
    pub vx_mps: f64,
    pub vy_mps: f64,
    pub heading_rad: f64,
    pub hold_rad: f64,
    pub radius_m: f64,
    pub max_rate_rad_s: f64,
    pub dt_s: f64,
}

/// The glance, plus the heading after the limited turn.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LookOutput {
    pub distance_m: f64,
    pub closure_mps: f64,
    pub captured: bool,
    pub eta_s: f64,
    pub aim_rad: f64,
    pub error_rad: f64,
    pub applied_rad: f64,
    pub heading_rad: f64,
}

/// Glances from the current pose, then turns the current heading toward that aim.
pub fn patrol_look(inp: &LookInput) -> Result<LookOutput, String> {
    let seen = patrol_glance(&GlanceInput {
        x_m: inp.x_m,
        y_m: inp.y_m,
        target_x_m: inp.target_x_m,
        target_y_m: inp.target_y_m,
        vx_mps: inp.vx_mps,
        vy_mps: inp.vy_mps,
        heading_rad: inp.heading_rad,
        hold_rad: inp.hold_rad,
        radius_m: inp.radius_m,
    })?;
    let stepped = step_patrol_yaw(&YawStepInput {
        heading_rad: inp.heading_rad,
        error_rad: seen.error_rad,
        max_rate_rad_s: inp.max_rate_rad_s,
        dt_s: inp.dt_s,
    })?;
    Ok(LookOutput {
        distance_m: seen.distance_m,
        closure_mps: seen.closure_mps,
        captured: seen.captured,
        eta_s: seen.eta_s,
        aim_rad: seen.aim_rad,
        error_rad: seen.error_rad,
        applied_rad: stepped.applied_rad,
        heading_rad: stepped.heading_rad,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample(tx: f64, vx: f64, heading: f64, rate: f64, radius: f64) -> LookInput {
        LookInput {
            x_m: 0.0,
            y_m: 0.0,
            target_x_m: tx,
            target_y_m: 0.0,
            vx_mps: vx,
            vy_mps: 0.0,
            heading_rad: heading,
            hold_rad: 0.0,
            radius_m: radius,
            max_rate_rad_s: rate,
            dt_s: 1.0,
        }
    }

    #[test]
    fn a_small_error_turns_in_place() {
        let out = patrol_look(&sample(10.0, 4.0, 0.1, 1.0, 1.0)).unwrap();
        assert!((out.distance_m - 10.0).abs() < 1e-12);
        assert!((out.closure_mps - 4.0).abs() < 1e-12);
        assert!(!out.captured);
        assert!((out.eta_s - 2.5).abs() < 1e-12);
        assert!((out.error_rad - -0.1).abs() < 1e-12);
        assert!((out.applied_rad - -0.1).abs() < 1e-12);
        assert!((out.heading_rad - 0.0).abs() < 1e-12);
    }

    #[test]
    fn a_capture_still_yaws_from_the_same_pose() {
        let out = patrol_look(&sample(0.0, 0.0, 0.0, 1.0, 1.0)).unwrap();
        assert!(out.captured);
        assert!((out.distance_m - 0.0).abs() < 1e-12);
        assert!((out.eta_s - 0.0).abs() < 1e-12);
        assert!((out.aim_rad - 0.0).abs() < 1e-12);
        assert!((out.heading_rad - 0.0).abs() < 1e-12);
    }

    #[test]
    fn a_zero_rate_is_rejected() {
        let err = patrol_look(&sample(10.0, 4.0, 0.1, 0.0, 1.0)).unwrap_err();
        assert_eq!(err, "max_rate_rad_s must be finite and > 0");
    }
}
