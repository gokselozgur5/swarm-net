//! Closure and sector switch from the same arrival step.

use crate::patrol_battery_gate::BatteryGateConfig;
use crate::patrol_glide::{patrol_glide, GlideInput};
use crate::patrol_handoff::{patrol_handoff, HandoffInput};
use crate::patrol_sector_scorer::{SectorCandidate, SectorScorerConfig};

/// Current pose, both targets, home, caps, and a tick for the walk, the yaw, and the step.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DockInput {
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
    pub press_dt_s: f64,
    pub radius_m: f64,
    pub current_soc: f64,
    pub headwind_factor: f64,
}

/// The glide result, plus a sector switch only when that step arrived.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DockOutput {
    pub x_m: f64,
    pub y_m: f64,
    pub heading_rad: f64,
    pub speed_mps: f64,
    pub remaining_m: f64,
    pub captured: bool,
    pub took_new: bool,
    pub closure_mps: f64,
    pub switch: bool,
    pub sector_id: Option<u32>,
    pub sector_score: Option<f64>,
}

/// Glides, then scores a handoff only when that same step arrived.
pub fn patrol_dock(
    gate: &BatteryGateConfig,
    score: &SectorScorerConfig,
    inp: &DockInput,
    next: &[SectorCandidate],
) -> Result<DockOutput, String> {
    let glided = patrol_glide(
        gate,
        &GlideInput {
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
            dt_s: inp.dt_s,
            next_dt_s: inp.next_dt_s,
            catch_dt_s: inp.catch_dt_s,
            press_dt_s: inp.press_dt_s,
            radius_m: inp.radius_m,
            current_soc: inp.current_soc,
            headwind_factor: inp.headwind_factor,
        },
    )?;
    let (aim_x, aim_y) = if glided.took_new {
        (inp.next_x_m, inp.next_y_m)
    } else {
        (inp.target_x_m, inp.target_y_m)
    };
    let (switch, sector_id, sector_score) = if glided.captured {
        let handed = patrol_handoff(
            &HandoffInput {
                x_m: glided.x_m,
                y_m: glided.y_m,
                target_x_m: aim_x,
                target_y_m: aim_y,
                radius_m: inp.radius_m,
            },
            score,
            next,
        )?;
        (handed.switch, handed.sector_id, handed.score)
    } else {
        (false, None, None)
    };
    Ok(DockOutput {
        x_m: glided.x_m,
        y_m: glided.y_m,
        heading_rad: glided.heading_rad,
        speed_mps: glided.speed_mps,
        remaining_m: glided.remaining_m,
        captured: glided.captured,
        took_new: glided.took_new,
        closure_mps: glided.closure_mps,
        switch,
        sector_id,
        sector_score,
    })
}
