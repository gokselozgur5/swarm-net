//! One more step along the order that left the handed station.

use crate::patrol_battery_gate::BatteryGateConfig;
use crate::patrol_fluff::{patrol_fluff, FluffInput};
use crate::patrol_pace::{patrol_pace, PaceInput};
use crate::patrol_sector_scorer::{SectorCandidate, SectorScorerConfig};
use crate::patrol_track_step::{step_patrol_track, TrackPose, TrackStepInput};

/// Current pose, the orders already flown, the next order, caps, and a tick for each step.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FluidInput {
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
    pub onward_x_m: f64,
    pub onward_y_m: f64,
    pub fire_x_m: f64,
    pub fire_y_m: f64,
    pub flip_x_m: f64,
    pub flip_y_m: f64,
    pub flue_x_m: f64,
    pub flue_y_m: f64,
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
    pub onward_rate_rad_s: f64,
    pub fire_rate_rad_s: f64,
    pub flip_rate_rad_s: f64,
    pub flue_rate_rad_s: f64,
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
    pub push_dt_s: f64,
    pub alight_dt_s: f64,
    pub onward_dt_s: f64,
    pub extend_dt_s: f64,
    pub fetch_dt_s: f64,
    pub fire_dt_s: f64,
    pub flash_dt_s: f64,
    pub flick_dt_s: f64,
    pub flip_dt_s: f64,
    pub flock_dt_s: f64,
    pub flop_dt_s: f64,
    pub flue_dt_s: f64,
    pub fluid_dt_s: f64,
    pub radius_m: f64,
    pub current_soc: f64,
    pub headwind_factor: f64,
}

/// The pose after one more step toward the order that left the handed station.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FluidOutput {
    pub x_m: f64,
    pub y_m: f64,
    pub heading_rad: f64,
    pub applied_rad: f64,
    pub speed_mps: f64,
    pub remaining_m: f64,
    pub flued: bool,
}

/// Walks one more step toward the order the fluff already measured, from that pose.
pub fn patrol_fluid(
    gate: &BatteryGateConfig,
    score: &SectorScorerConfig,
    inp: &FluidInput,
    next: &[SectorCandidate],
) -> Result<FluidOutput, String> {
    let lit = patrol_fluff(
        gate,
        score,
        &FluffInput {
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
            onward_x_m: inp.onward_x_m,
            onward_y_m: inp.onward_y_m,
            fire_x_m: inp.fire_x_m,
            fire_y_m: inp.fire_y_m,
            flip_x_m: inp.flip_x_m,
            flip_y_m: inp.flip_y_m,
            flue_x_m: inp.flue_x_m,
            flue_y_m: inp.flue_y_m,
            hold_rad: inp.hold_rad,
            heading_rad: inp.heading_rad,
            max_speed_mps: inp.max_speed_mps,
            max_rate_rad_s: inp.max_rate_rad_s,
            catch_rate_rad_s: inp.catch_rate_rad_s,
            quit_rate_rad_s: inp.quit_rate_rad_s,
            true_rate_rad_s: inp.true_rate_rad_s,
            steady_rate_rad_s: inp.steady_rate_rad_s,
            depart_rate_rad_s: inp.depart_rate_rad_s,
            bear_rate_rad_s: inp.bear_rate_rad_s,
            onward_rate_rad_s: inp.onward_rate_rad_s,
            fire_rate_rad_s: inp.fire_rate_rad_s,
            flip_rate_rad_s: inp.flip_rate_rad_s,
            flue_rate_rad_s: inp.flue_rate_rad_s,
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
            bear_dt_s: inp.bear_dt_s,
            push_dt_s: inp.push_dt_s,
            alight_dt_s: inp.alight_dt_s,
            onward_dt_s: inp.onward_dt_s,
            extend_dt_s: inp.extend_dt_s,
            fetch_dt_s: inp.fetch_dt_s,
            fire_dt_s: inp.fire_dt_s,
            flash_dt_s: inp.flash_dt_s,
            flick_dt_s: inp.flick_dt_s,
            flip_dt_s: inp.flip_dt_s,
            flock_dt_s: inp.flock_dt_s,
            flop_dt_s: inp.flop_dt_s,
            flue_dt_s: inp.flue_dt_s,
            radius_m: inp.radius_m,
            current_soc: inp.current_soc,
            headwind_factor: inp.headwind_factor,
        },
        next,
    )?;
    if !lit.flued || lit.speed_mps == 0.0 || lit.remaining_m == 0.0 {
        return Ok(FluidOutput {
            x_m: lit.x_m,
            y_m: lit.y_m,
            heading_rad: lit.heading_rad,
            applied_rad: lit.applied_rad,
            speed_mps: lit.speed_mps,
            remaining_m: lit.remaining_m,
            flued: lit.flued,
        });
    }
    let speed_mps = patrol_pace(&PaceInput {
        remaining_m: lit.remaining_m,
        dt_s: inp.fluid_dt_s,
        max_speed_mps: inp.max_speed_mps,
    })
    .map_err(str::to_string)?;
    let stepped = step_patrol_track(&TrackStepInput {
        pose: TrackPose {
            x_m: lit.x_m,
            y_m: lit.y_m,
        },
        target: TrackPose {
            x_m: inp.flue_x_m,
            y_m: inp.flue_y_m,
        },
        speed_mps,
        dt_s: inp.fluid_dt_s,
    })
    .map_err(str::to_string)?;
    Ok(FluidOutput {
        x_m: stepped.pose.x_m,
        y_m: stepped.pose.y_m,
        heading_rad: lit.heading_rad,
        applied_rad: lit.applied_rad,
        speed_mps,
        remaining_m: stepped.remaining_m,
        flued: lit.flued,
    })
}
