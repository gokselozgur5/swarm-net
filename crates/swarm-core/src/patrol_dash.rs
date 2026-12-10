//! Pace one step from the pose the vehicle already has.

use crate::patrol_capture::{evaluate_capture, CaptureInput, CapturePose};
use crate::patrol_pace::{patrol_pace, PaceInput};
use crate::patrol_time_to_go::{patrol_time_to_go, TimeToGoInput};
use crate::patrol_track_step::{step_patrol_track, TrackPose, TrackStepInput};
use crate::patrol_turn::{patrol_turn, TurnInput};

/// Pose, target, heading, speed cap, yaw cap, time step, and capture radius.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DashInput {
    pub x_m: f64,
    pub y_m: f64,
    pub target_x_m: f64,
    pub target_y_m: f64,
    pub hold_rad: f64,
    pub heading_rad: f64,
    pub max_speed_mps: f64,
    pub max_rate_rad_s: f64,
    pub dt_s: f64,
    pub radius_m: f64,
}

/// Pose and heading after the paced step, plus the speed that was used.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DashOutput {
    pub x_m: f64,
    pub y_m: f64,
    pub heading_rad: f64,
    pub applied_rad: f64,
    pub speed_mps: f64,
    pub remaining_m: f64,
    pub reached: bool,
    pub captured: bool,
    pub eta_s: f64,
}

/// Holds inside the radius. Outside, walks at the paced speed and yaws from here.
pub fn patrol_dash(inp: &DashInput) -> Result<DashOutput, String> {
    let target = CapturePose {
        x_m: inp.target_x_m,
        y_m: inp.target_y_m,
    };
    let here = evaluate_capture(&CaptureInput {
        pose: CapturePose {
            x_m: inp.x_m,
            y_m: inp.y_m,
        },
        target,
        radius_m: inp.radius_m,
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
    if here.captured {
        return Ok(DashOutput {
            x_m: inp.x_m,
            y_m: inp.y_m,
            heading_rad: turned.heading_rad,
            applied_rad: turned.applied_rad,
            speed_mps: 0.0,
            remaining_m: here.distance_m,
            reached: here.distance_m == 0.0,
            captured: true,
            eta_s: 0.0,
        });
    }
    let speed_mps = patrol_pace(&PaceInput {
        remaining_m: here.distance_m,
        dt_s: inp.dt_s,
        max_speed_mps: inp.max_speed_mps,
    })
    .map_err(str::to_string)?;
    let walked = step_patrol_track(&TrackStepInput {
        pose: TrackPose {
            x_m: inp.x_m,
            y_m: inp.y_m,
        },
        target: TrackPose {
            x_m: inp.target_x_m,
            y_m: inp.target_y_m,
        },
        speed_mps,
        dt_s: inp.dt_s,
    })
    .map_err(str::to_string)?;
    let eta_s = patrol_time_to_go(&TimeToGoInput {
        remaining_m: walked.remaining_m,
        speed_mps,
    })
    .map_err(str::to_string)?;
    let there = evaluate_capture(&CaptureInput {
        pose: CapturePose {
            x_m: walked.pose.x_m,
            y_m: walked.pose.y_m,
        },
        target,
        radius_m: inp.radius_m,
    })
    .map_err(str::to_string)?;
    Ok(DashOutput {
        x_m: walked.pose.x_m,
        y_m: walked.pose.y_m,
        heading_rad: turned.heading_rad,
        applied_rad: turned.applied_rad,
        speed_mps,
        remaining_m: walked.remaining_m,
        reached: walked.reached,
        captured: there.captured,
        eta_s,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample(tx: f64, heading: f64, max_speed: f64, dt: f64, radius: f64) -> DashInput {
        DashInput {
            x_m: 0.0,
            y_m: 0.0,
            target_x_m: tx,
            target_y_m: 0.0,
            hold_rad: 0.0,
            heading_rad: heading,
            max_speed_mps: max_speed,
            max_rate_rad_s: 1.0,
            dt_s: dt,
            radius_m: radius,
        }
    }

    #[test]
    fn the_cap_limits_the_step() {
        let out = patrol_dash(&sample(10.0, 0.2, 4.0, 2.0, 1.0)).unwrap();
        assert!((out.speed_mps - 4.0).abs() < 1e-12);
        assert!((out.x_m - 8.0).abs() < 1e-12);
        assert!((out.remaining_m - 2.0).abs() < 1e-12);
        assert!((out.eta_s - 0.5).abs() < 1e-12);
        assert!(!out.reached);
        assert!(!out.captured);
        assert!((out.applied_rad - -0.2).abs() < 1e-12);
        assert!((out.heading_rad - 0.0).abs() < 1e-12);
    }

    #[test]
    fn an_open_cap_arrives_in_one_step() {
        let out = patrol_dash(&sample(10.0, 0.0, 5.0, 4.0, 1.0)).unwrap();
        assert!((out.speed_mps - 2.5).abs() < 1e-12);
        assert!((out.x_m - 10.0).abs() < 1e-12);
        assert!((out.remaining_m - 0.0).abs() < 1e-12);
        assert!(out.reached);
        assert!(out.captured);
        assert!((out.eta_s - 0.0).abs() < 1e-12);
    }

    #[test]
    fn inside_the_radius_the_pose_stays() {
        let out = patrol_dash(&sample(3.0, 0.2, 5.0, 1.0, 4.0)).unwrap();
        assert!((out.x_m - 0.0).abs() < 1e-12);
        assert!((out.speed_mps - 0.0).abs() < 1e-12);
        assert!((out.remaining_m - 3.0).abs() < 1e-12);
        assert!(out.captured);
        assert!((out.eta_s - 0.0).abs() < 1e-12);
        assert!((out.heading_rad - 0.0).abs() < 1e-12);
    }
}
