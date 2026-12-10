//! The next tick yaws the remaining slip. The pose does not move.

use crate::patrol_battery_gate::BatteryGateConfig;
use crate::patrol_slip::{patrol_slip, SlipInput};
use crate::patrol_yaw_step::{step_patrol_yaw, YawStepInput};

/// Current pose, both targets, home, caps, the walk ticks, and the yaw tick.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CatchInput {
    pub x_m: f64,
    pub y_m: f64,
    pub target_x_m: f64,
    pub target_y_m: f64,
    pub next_x_m: f64,
    pub next_y_m: f64,
    pub home_x_m: f64,
    pub home_y_m: f64,
    pub hold_rad: f64,
    pub heading_rad: f64,
    pub max_speed_mps: f64,
    pub max_rate_rad_s: f64,
    pub catch_rate_rad_s: f64,
    pub dt_s: f64,
    pub next_dt_s: f64,
    pub catch_dt_s: f64,
    pub radius_m: f64,
    pub current_soc: f64,
    pub headwind_factor: f64,
}

/// Pose left by the slip, plus the yaw that ate the remaining slip.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CatchOutput {
    pub x_m: f64,
    pub y_m: f64,
    pub heading_rad: f64,
    pub applied_rad: f64,
    pub speed_mps: f64,
    pub remaining_m: f64,
    pub took_new: bool,
    pub closure_mps: f64,
    pub slip_rad: f64,
}

/// Yaws the remaining slip on its own tick. The pose stays where the slip left it.
pub fn patrol_catch(cfg: &BatteryGateConfig, inp: &CatchInput) -> Result<CatchOutput, String> {
    let slipped = patrol_slip(
        cfg,
        &SlipInput {
            x_m: inp.x_m,
            y_m: inp.y_m,
            target_x_m: inp.target_x_m,
            target_y_m: inp.target_y_m,
            next_x_m: inp.next_x_m,
            next_y_m: inp.next_y_m,
            home_x_m: inp.home_x_m,
            home_y_m: inp.home_y_m,
            hold_rad: inp.hold_rad,
            heading_rad: inp.heading_rad,
            max_speed_mps: inp.max_speed_mps,
            max_rate_rad_s: inp.max_rate_rad_s,
            dt_s: inp.dt_s,
            next_dt_s: inp.next_dt_s,
            radius_m: inp.radius_m,
            current_soc: inp.current_soc,
            headwind_factor: inp.headwind_factor,
        },
    )?;
    let (heading_rad, applied_rad) = if slipped.slip_rad == 0.0 {
        (slipped.heading_rad, 0.0)
    } else {
        let turned = step_patrol_yaw(&YawStepInput {
            heading_rad: slipped.heading_rad,
            error_rad: slipped.slip_rad,
            max_rate_rad_s: inp.catch_rate_rad_s,
            dt_s: inp.catch_dt_s,
        })?;
        (turned.heading_rad, turned.applied_rad)
    };
    Ok(CatchOutput {
        x_m: slipped.x_m,
        y_m: slipped.y_m,
        heading_rad,
        applied_rad,
        speed_mps: slipped.speed_mps,
        remaining_m: slipped.remaining_m,
        took_new: slipped.took_new,
        closure_mps: slipped.closure_mps,
        slip_rad: slipped.slip_rad,
    })
}

