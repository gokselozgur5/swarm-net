//! Closing speed of the walk home from the pose a switch left.

use crate::patrol_battery_gate::BatteryGateConfig;
use crate::patrol_closure::{evaluate_closure, ClosureInput, ClosurePose};
use crate::patrol_haul::{patrol_haul, HaulInput};
use crate::patrol_sector_scorer::{SectorCandidate, SectorScorerConfig};

/// Current pose, both targets, home, caps, and a tick for each earlier step plus the haul.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MoorInput {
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
    pub quit_rate_rad_s: f64,
    pub dt_s: f64,
    pub next_dt_s: f64,
    pub catch_dt_s: f64,
    pub press_dt_s: f64,
    pub quit_dt_s: f64,
    pub haul_dt_s: f64,
    pub radius_m: f64,
    pub current_soc: f64,
    pub headwind_factor: f64,
}

/// The haul result, plus the closing speed of that homeward step.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MoorOutput {
    pub x_m: f64,
    pub y_m: f64,
    pub heading_rad: f64,
    pub speed_mps: f64,
    pub remaining_m: f64,
    pub switch: bool,
    pub closure_mps: f64,
}

/// Reads the closing speed of the step the haul just flew toward home.
pub fn patrol_moor(
    gate: &BatteryGateConfig,
    score: &SectorScorerConfig,
    inp: &MoorInput,
    next: &[SectorCandidate],
) -> Result<MoorOutput, String> {
    let hauled = patrol_haul(
        gate,
        score,
        &HaulInput {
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
            catch_rate_rad_s: inp.catch_rate_rad_s,
            quit_rate_rad_s: inp.quit_rate_rad_s,
            dt_s: inp.dt_s,
            next_dt_s: inp.next_dt_s,
            catch_dt_s: inp.catch_dt_s,
            press_dt_s: inp.press_dt_s,
            quit_dt_s: inp.quit_dt_s,
            haul_dt_s: inp.haul_dt_s,
            radius_m: inp.radius_m,
            current_soc: inp.current_soc,
            headwind_factor: inp.headwind_factor,
        },
        next,
    )?;
    let (vx_mps, vy_mps) = if hauled.remaining_m == 0.0 || hauled.speed_mps == 0.0 {
        (0.0, 0.0)
    } else {
        let scale = hauled.speed_mps / hauled.remaining_m;
        (
            (inp.home_x_m - hauled.x_m) * scale,
            (inp.home_y_m - hauled.y_m) * scale,
        )
    };
    let closing = evaluate_closure(&ClosureInput {
        pose: ClosurePose {
            x_m: hauled.x_m,
            y_m: hauled.y_m,
        },
        target: ClosurePose {
            x_m: inp.home_x_m,
            y_m: inp.home_y_m,
        },
        vx_mps,
        vy_mps,
    })
    .map_err(str::to_string)?;
    Ok(MoorOutput {
        x_m: hauled.x_m,
        y_m: hauled.y_m,
        heading_rad: hauled.heading_rad,
        speed_mps: hauled.speed_mps,
        remaining_m: hauled.remaining_m,
        switch: hauled.switch,
        closure_mps: closing.closure_mps,
    })
}
