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
