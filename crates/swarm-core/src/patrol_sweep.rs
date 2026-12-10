//! Stride from the current pose, then glance from the pose just reached.

use crate::patrol_glance::{patrol_glance, GlanceInput};
use crate::patrol_stride::{patrol_stride, StrideInput};

/// Pose, target, heading, speed, yaw cap, velocity, and capture radius.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SweepInput {
    pub x_m: f64,
    pub y_m: f64,
    pub target_x_m: f64,
    pub target_y_m: f64,
    pub hold_rad: f64,
    pub heading_rad: f64,
    pub speed_mps: f64,
    pub max_rate_rad_s: f64,
    pub dt_s: f64,
    pub vx_mps: f64,
    pub vy_mps: f64,
    pub radius_m: f64,
}

/// Pose and heading after the stride, plus what the glance sees from there.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SweepOutput {
    pub x_m: f64,
    pub y_m: f64,
    pub heading_rad: f64,
    pub applied_rad: f64,
    pub remaining_m: f64,
    pub reached: bool,
    pub distance_m: f64,
    pub closure_mps: f64,
    pub captured: bool,
    pub eta_s: f64,
    pub aim_rad: f64,
    pub error_rad: f64,
}

/// Walks and yaws, then reads range and heading error from the pose just reached.
pub fn patrol_sweep(inp: &SweepInput) -> Result<SweepOutput, String> {
    let stepped = patrol_stride(&StrideInput {
        x_m: inp.x_m,
        y_m: inp.y_m,
        target_x_m: inp.target_x_m,
        target_y_m: inp.target_y_m,
        hold_rad: inp.hold_rad,
        heading_rad: inp.heading_rad,
        speed_mps: inp.speed_mps,
        max_rate_rad_s: inp.max_rate_rad_s,
        dt_s: inp.dt_s,
    })?;
    let seen = patrol_glance(&GlanceInput {
        x_m: stepped.x_m,
        y_m: stepped.y_m,
        target_x_m: inp.target_x_m,
        target_y_m: inp.target_y_m,
        vx_mps: inp.vx_mps,
        vy_mps: inp.vy_mps,
        heading_rad: stepped.heading_rad,
        hold_rad: inp.hold_rad,
        radius_m: inp.radius_m,
    })?;
    Ok(SweepOutput {
        x_m: stepped.x_m,
        y_m: stepped.y_m,
        heading_rad: stepped.heading_rad,
        applied_rad: stepped.applied_rad,
        remaining_m: stepped.remaining_m,
        reached: stepped.reached,
        distance_m: seen.distance_m,
        closure_mps: seen.closure_mps,
        captured: seen.captured,
        eta_s: seen.eta_s,
        aim_rad: seen.aim_rad,
        error_rad: seen.error_rad,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample(tx: f64, heading: f64, speed: f64, rate: f64, vx: f64, radius: f64) -> SweepInput {
        SweepInput {
            x_m: 0.0,
            y_m: 0.0,
            target_x_m: tx,
            target_y_m: 0.0,
            hold_rad: 0.0,
            heading_rad: heading,
            speed_mps: speed,
            max_rate_rad_s: rate,
            dt_s: 1.0,
            vx_mps: vx,
            vy_mps: 0.0,
            radius_m: radius,
        }
    }

    #[test]
    fn glances_from_the_pose_the_stride_reached() {
        let out = patrol_sweep(&sample(10.0, 0.2, 5.0, 1.0, 5.0, 1.0)).unwrap();
        assert!((out.x_m - 5.0).abs() < 1e-12);
        assert!((out.heading_rad - 0.0).abs() < 1e-12);
        assert!((out.applied_rad - -0.2).abs() < 1e-12);
        assert!((out.remaining_m - 5.0).abs() < 1e-12);
        assert!(!out.reached);
        assert!((out.distance_m - 5.0).abs() < 1e-12);
        assert!((out.closure_mps - 5.0).abs() < 1e-12);
        assert!(!out.captured);
        assert!((out.eta_s - 1.0).abs() < 1e-12);
        assert!((out.error_rad - 0.0).abs() < 1e-12);
    }

    #[test]
    fn arrival_is_captured_with_zero_eta() {
        let out = patrol_sweep(&sample(4.0, 0.0, 5.0, 1.0, 0.0, 1.0)).unwrap();
        assert!((out.x_m - 4.0).abs() < 1e-12);
        assert!(out.reached);
        assert!((out.remaining_m - 0.0).abs() < 1e-12);
        assert!((out.distance_m - 0.0).abs() < 1e-12);
        assert!(out.captured);
        assert!((out.eta_s - 0.0).abs() < 1e-12);
    }

    #[test]
    fn a_zero_rate_is_rejected() {
        let err = patrol_sweep(&sample(10.0, 0.2, 5.0, 0.0, 5.0, 1.0)).unwrap_err();
        assert_eq!(err, "max_rate_rad_s must be finite and > 0");
    }
}
