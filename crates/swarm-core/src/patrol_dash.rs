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
