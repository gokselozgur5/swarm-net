//! Closing speed from the pose a paced dash just reached.

use crate::patrol_closure::{evaluate_closure, ClosureInput, ClosurePose};
use crate::patrol_dash::{patrol_dash, DashInput};

/// Pose, target, heading, speed cap, yaw cap, time step, and capture radius.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AfterInput {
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

/// The dash result, plus the closing speed from the pose just reached.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AfterOutput {
    pub x_m: f64,
    pub y_m: f64,
    pub heading_rad: f64,
    pub speed_mps: f64,
    pub remaining_m: f64,
    pub captured: bool,
    pub eta_s: f64,
    pub closure_mps: f64,
}

/// Dashes from the current pose, then reads the closing speed from where it landed.
pub fn patrol_after(inp: &AfterInput) -> Result<AfterOutput, String> {
    let dashed = patrol_dash(&DashInput {
        x_m: inp.x_m,
        y_m: inp.y_m,
        target_x_m: inp.target_x_m,
        target_y_m: inp.target_y_m,
        hold_rad: inp.hold_rad,
        heading_rad: inp.heading_rad,
        max_speed_mps: inp.max_speed_mps,
        max_rate_rad_s: inp.max_rate_rad_s,
        dt_s: inp.dt_s,
        radius_m: inp.radius_m,
    })?;
    let (vx_mps, vy_mps) = if dashed.remaining_m == 0.0 || dashed.speed_mps == 0.0 {
        (0.0, 0.0)
    } else {
        let scale = dashed.speed_mps / dashed.remaining_m;
        (
            (inp.target_x_m - dashed.x_m) * scale,
            (inp.target_y_m - dashed.y_m) * scale,
        )
    };
    let closing = evaluate_closure(&ClosureInput {
        pose: ClosurePose {
            x_m: dashed.x_m,
            y_m: dashed.y_m,
        },
        target: ClosurePose {
            x_m: inp.target_x_m,
            y_m: inp.target_y_m,
        },
        vx_mps,
        vy_mps,
    })
    .map_err(str::to_string)?;
    Ok(AfterOutput {
        x_m: dashed.x_m,
        y_m: dashed.y_m,
        heading_rad: dashed.heading_rad,
        speed_mps: dashed.speed_mps,
        remaining_m: dashed.remaining_m,
        captured: dashed.captured,
        eta_s: dashed.eta_s,
        closure_mps: closing.closure_mps,
    })
}
