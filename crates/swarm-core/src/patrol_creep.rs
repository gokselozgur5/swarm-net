//! Closing speed of the step taken after the nose caught the homeward track.

use crate::patrol_battery_gate::BatteryGateConfig;
use crate::patrol_closure::{evaluate_closure, ClosureInput, ClosurePose};
use crate::patrol_inch::{patrol_inch, InchInput};
use crate::patrol_sector_scorer::{SectorCandidate, SectorScorerConfig};

/// Current pose, both targets, home, caps, and a tick for each earlier step plus the inch.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CreepInput {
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
    pub true_rate_rad_s: f64,
    pub dt_s: f64,
    pub next_dt_s: f64,
    pub catch_dt_s: f64,
    pub press_dt_s: f64,
    pub quit_dt_s: f64,
    pub haul_dt_s: f64,
    pub true_dt_s: f64,
    pub inch_dt_s: f64,
    pub radius_m: f64,
    pub current_soc: f64,
    pub headwind_factor: f64,
}

/// The inch result, plus the closing speed of that extra step.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CreepOutput {
    pub x_m: f64,
    pub y_m: f64,
    pub heading_rad: f64,
    pub applied_rad: f64,
    pub speed_mps: f64,
    pub remaining_m: f64,
    pub switch: bool,
    pub closure_mps: f64,
}

/// Reads the closing speed of the step the inch just flew toward home.
pub fn patrol_creep(
    gate: &BatteryGateConfig,
    score: &SectorScorerConfig,
    inp: &CreepInput,
    next: &[SectorCandidate],
) -> Result<CreepOutput, String> {
    let inched = patrol_inch(
        gate,
        score,
        &InchInput {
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
            true_rate_rad_s: inp.true_rate_rad_s,
            dt_s: inp.dt_s,
            next_dt_s: inp.next_dt_s,
            catch_dt_s: inp.catch_dt_s,
            press_dt_s: inp.press_dt_s,
            quit_dt_s: inp.quit_dt_s,
            haul_dt_s: inp.haul_dt_s,
            true_dt_s: inp.true_dt_s,
            inch_dt_s: inp.inch_dt_s,
            radius_m: inp.radius_m,
            current_soc: inp.current_soc,
            headwind_factor: inp.headwind_factor,
        },
        next,
    )?;
    let (vx_mps, vy_mps) = if inched.remaining_m == 0.0 || inched.speed_mps == 0.0 {
        (0.0, 0.0)
    } else {
        let scale = inched.speed_mps / inched.remaining_m;
        (
            (inp.home_x_m - inched.x_m) * scale,
            (inp.home_y_m - inched.y_m) * scale,
        )
    };
    let closing = evaluate_closure(&ClosureInput {
        pose: ClosurePose {
            x_m: inched.x_m,
            y_m: inched.y_m,
        },
        target: ClosurePose {
            x_m: inp.home_x_m,
            y_m: inp.home_y_m,
        },
        vx_mps,
        vy_mps,
    })
    .map_err(str::to_string)?;
    Ok(CreepOutput {
        x_m: inched.x_m,
        y_m: inched.y_m,
        heading_rad: inched.heading_rad,
        applied_rad: inched.applied_rad,
        speed_mps: inched.speed_mps,
        remaining_m: inched.remaining_m,
        switch: inched.switch,
        closure_mps: closing.closure_mps,
    })
}
