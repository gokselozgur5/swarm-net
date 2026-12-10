//! The nose finishes onto the order that just left home.

use crate::patrol_battery_gate::BatteryGateConfig;
use crate::patrol_cast::{patrol_cast, CastInput};
use crate::patrol_sector_scorer::{SectorCandidate, SectorScorerConfig};
use crate::patrol_turn::{patrol_turn, TurnInput};

/// Current pose, both old targets, home, the new order, caps, and a tick for the nose.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BearInput {
    pub x_m: f64,
    pub y_m: f64,
    pub target_x_m: f64,
    pub target_y_m: f64,
    pub next_x_m: f64,
    pub next_y_m: f64,
    pub home_x_m: f64,
    pub home_y_m: f64,
    pub depart_x_m: f64,
    pub depart_y_m: f64,
    pub hold_rad: f64,
    pub heading_rad: f64,
    pub max_speed_mps: f64,
    pub max_rate_rad_s: f64,
    pub catch_rate_rad_s: f64,
    pub quit_rate_rad_s: f64,
    pub true_rate_rad_s: f64,
    pub steady_rate_rad_s: f64,
    pub depart_rate_rad_s: f64,
    pub bear_rate_rad_s: f64,
    pub dt_s: f64,
    pub next_dt_s: f64,
    pub catch_dt_s: f64,
    pub press_dt_s: f64,
    pub quit_dt_s: f64,
    pub haul_dt_s: f64,
    pub true_dt_s: f64,
    pub inch_dt_s: f64,
    pub steady_dt_s: f64,
    pub nest_dt_s: f64,
    pub depart_dt_s: f64,
    pub bear_dt_s: f64,
    pub radius_m: f64,
    pub current_soc: f64,
    pub headwind_factor: f64,
}

/// The cast result, plus the turn that finishes the nose onto the new order.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BearOutput {
    pub x_m: f64,
    pub y_m: f64,
    pub heading_rad: f64,
    pub applied_rad: f64,
    pub speed_mps: f64,
    pub remaining_m: f64,
    pub departed: bool,
    pub closure_mps: f64,
}

/// Turns the nose onto the new order only while the departure is still short of it.
pub fn patrol_bear(
    gate: &BatteryGateConfig,
    score: &SectorScorerConfig,
    inp: &BearInput,
    next: &[SectorCandidate],
) -> Result<BearOutput, String> {
    let cast = patrol_cast(
        gate,
        score,
        &CastInput {
            x_m: inp.x_m,
            y_m: inp.y_m,
            target_x_m: inp.target_x_m,
            target_y_m: inp.target_y_m,
            next_x_m: inp.next_x_m,
            next_y_m: inp.next_y_m,
            home_x_m: inp.home_x_m,
            home_y_m: inp.home_y_m,
            depart_x_m: inp.depart_x_m,
            depart_y_m: inp.depart_y_m,
            hold_rad: inp.hold_rad,
            heading_rad: inp.heading_rad,
            max_speed_mps: inp.max_speed_mps,
            max_rate_rad_s: inp.max_rate_rad_s,
            catch_rate_rad_s: inp.catch_rate_rad_s,
            quit_rate_rad_s: inp.quit_rate_rad_s,
            true_rate_rad_s: inp.true_rate_rad_s,
            steady_rate_rad_s: inp.steady_rate_rad_s,
            depart_rate_rad_s: inp.depart_rate_rad_s,
            dt_s: inp.dt_s,
            next_dt_s: inp.next_dt_s,
            catch_dt_s: inp.catch_dt_s,
            press_dt_s: inp.press_dt_s,
            quit_dt_s: inp.quit_dt_s,
            haul_dt_s: inp.haul_dt_s,
            true_dt_s: inp.true_dt_s,
            inch_dt_s: inp.inch_dt_s,
            steady_dt_s: inp.steady_dt_s,
            nest_dt_s: inp.nest_dt_s,
            depart_dt_s: inp.depart_dt_s,
            radius_m: inp.radius_m,
            current_soc: inp.current_soc,
            headwind_factor: inp.headwind_factor,
        },
        next,
    )?;
    let (heading_rad, applied_rad) =
        if cast.departed && cast.speed_mps > 0.0 && cast.remaining_m > 0.0 {
            let turned = patrol_turn(&TurnInput {
                x_m: cast.x_m,
                y_m: cast.y_m,
                target_x_m: inp.depart_x_m,
                target_y_m: inp.depart_y_m,
                hold_rad: inp.hold_rad,
                heading_rad: cast.heading_rad,
                max_rate_rad_s: inp.bear_rate_rad_s,
                dt_s: inp.bear_dt_s,
            })?;
            (turned.heading_rad, turned.applied_rad)
        } else {
            (cast.heading_rad, 0.0)
        };
    Ok(BearOutput {
        x_m: cast.x_m,
        y_m: cast.y_m,
        heading_rad,
        applied_rad,
        speed_mps: cast.speed_mps,
        remaining_m: cast.remaining_m,
        departed: cast.departed,
        closure_mps: cast.closure_mps,
    })
}
