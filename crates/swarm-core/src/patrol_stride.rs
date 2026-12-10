//! Walk and turn from the pose and heading the vehicle already has.

use crate::patrol_track_step::{step_patrol_track, TrackPose, TrackStepInput};
use crate::patrol_turn::{patrol_turn, TurnInput};

/// Pose, target, hold, heading, speed, yaw-rate cap, and time step for one stride.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StrideInput {
    pub x_m: f64,
    pub y_m: f64,
    pub target_x_m: f64,
    pub target_y_m: f64,
    pub hold_rad: f64,
    pub heading_rad: f64,
    pub speed_mps: f64,
    pub max_rate_rad_s: f64,
    pub dt_s: f64,
}

/// Pose and heading after the tick, plus the aim, the error, and the turn applied.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StrideOutput {
    pub x_m: f64,
    pub y_m: f64,
    pub heading_rad: f64,
    pub remaining_m: f64,
    pub reached: bool,
    pub aim_rad: f64,
    pub error_rad: f64,
    pub applied_rad: f64,
}

/// Walks toward the target and turns toward the aim, both from the current pose.
pub fn patrol_stride(inp: &StrideInput) -> Result<StrideOutput, String> {
    let walked = step_patrol_track(&TrackStepInput {
        pose: TrackPose {
            x_m: inp.x_m,
            y_m: inp.y_m,
        },
        target: TrackPose {
            x_m: inp.target_x_m,
            y_m: inp.target_y_m,
        },
        speed_mps: inp.speed_mps,
        dt_s: inp.dt_s,
    })
    .map_err(str::to_string)?;
    let turned = patrol_turn(&TurnInput {
        x_m: inp.x_m,
        y_m: inp.y_m,
        target_x_m: inp.target_x_m,
        target_y_m: inp.target_y_m,
        hold_rad: inp.hold_rad,
        heading_rad: inp.heading_rad,
        max_rate_rad_s: inp.max_rate_rad_s,
        dt_s: inp.dt_s,
    })?;
    Ok(StrideOutput {
        x_m: walked.pose.x_m,
        y_m: walked.pose.y_m,
        heading_rad: turned.heading_rad,
        remaining_m: walked.remaining_m,
        reached: walked.reached,
        aim_rad: turned.aim_rad,
        error_rad: turned.error_rad,
        applied_rad: turned.applied_rad,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample(
        x: f64,
        y: f64,
        tx: f64,
        ty: f64,
        heading: f64,
        speed: f64,
        rate: f64,
        dt: f64,
    ) -> StrideInput {
        StrideInput {
            x_m: x,
            y_m: y,
            target_x_m: tx,
            target_y_m: ty,
            hold_rad: 0.0,
            heading_rad: heading,
            speed_mps: speed,
            max_rate_rad_s: rate,
            dt_s: dt,
        }
    }

    #[test]
    fn walks_and_turns_from_the_current_pose() {
        let out = patrol_stride(&sample(2.0, -3.0, 12.0, -3.0, 0.2, 5.0, 1.0, 1.0)).unwrap();
        assert!((out.x_m - 7.0).abs() < 1e-12);
        assert!((out.y_m - -3.0).abs() < 1e-12);
        assert!((out.remaining_m - 5.0).abs() < 1e-12);
        assert!(!out.reached);
        assert!((out.aim_rad - 0.0).abs() < 1e-12);
        assert!((out.error_rad - -0.2).abs() < 1e-12);
        assert!((out.applied_rad - -0.2).abs() < 1e-12);
        assert!((out.heading_rad - 0.0).abs() < 1e-12);
    }

    #[test]
    fn a_large_yaw_error_is_clamped() {
        let out = patrol_stride(&sample(0.0, 0.0, 0.0, 10.0, 0.0, 5.0, 0.4, 0.5)).unwrap();
        assert!((out.x_m - 0.0).abs() < 1e-12);
        assert!((out.y_m - 2.5).abs() < 1e-12);
        assert!((out.remaining_m - 7.5).abs() < 1e-12);
        assert!((out.aim_rad - std::f64::consts::FRAC_PI_2).abs() < 1e-12);
        assert!((out.applied_rad - 0.2).abs() < 1e-12);
        assert!((out.heading_rad - 0.2).abs() < 1e-12);
    }

    #[test]
    fn a_stopped_vehicle_holds_its_pose() {
        let out = patrol_stride(&sample(2.0, -3.0, 12.0, -3.0, 0.2, 0.0, 1.0, 1.0)).unwrap();
        assert!((out.x_m - 2.0).abs() < 1e-12);
        assert!((out.y_m - -3.0).abs() < 1e-12);
        assert!((out.remaining_m - 10.0).abs() < 1e-12);
        assert!(!out.reached);
        assert!((out.heading_rad - 0.0).abs() < 1e-12);
    }
}
