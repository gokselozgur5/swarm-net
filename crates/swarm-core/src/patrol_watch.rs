//! Hold inside the capture radius. Otherwise step the leg and measure again.

use crate::patrol_capture::{evaluate_capture, CaptureInput, CapturePose};
use crate::patrol_leg_tick::{tick_patrol_leg, LegTickInput};
use crate::patrol_track_step::TrackPose;

/// Current pose, aim point, speed, time step, and capture radius.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WatchInput {
    pub x_m: f64,
    pub y_m: f64,
    pub target_x_m: f64,
    pub target_y_m: f64,
    pub speed_mps: f64,
    pub dt_s: f64,
    pub radius_m: f64,
}

/// Pose after the watch, range to the target, capture flag, and seconds left.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WatchOutput {
    pub x_m: f64,
    pub y_m: f64,
    pub distance_m: f64,
    pub captured: bool,
    pub eta_s: f64,
}

/// Stays put inside the radius. Outside, advances from the current pose and measures again.
pub fn watch_patrol(inp: &WatchInput) -> Result<WatchOutput, &'static str> {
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
    })?;
    if here.captured {
        return Ok(WatchOutput {
            x_m: inp.x_m,
            y_m: inp.y_m,
            distance_m: here.distance_m,
            captured: true,
            eta_s: 0.0,
        });
    }
    let stepped = tick_patrol_leg(&LegTickInput {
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
    })?;
    let there = evaluate_capture(&CaptureInput {
        pose: CapturePose {
            x_m: stepped.pose.x_m,
            y_m: stepped.pose.y_m,
        },
        target,
        radius_m: inp.radius_m,
    })?;
    Ok(WatchOutput {
        x_m: stepped.pose.x_m,
        y_m: stepped.pose.y_m,
        distance_m: there.distance_m,
        captured: there.captured,
        eta_s: stepped.eta_s,
    })
}
