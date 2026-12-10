//! A switched arrival walks toward home from the pose it already has.

use crate::patrol_battery_gate::BatteryGateConfig;
use crate::patrol_capture::{evaluate_capture, CaptureInput, CapturePose};
use crate::patrol_pace::{patrol_pace, PaceInput};
use crate::patrol_quit::{patrol_quit, QuitInput};
use crate::patrol_sector_scorer::{SectorCandidate, SectorScorerConfig};
use crate::patrol_track_step::{step_patrol_track, TrackPose, TrackStepInput};

/// Current pose, both targets, home, caps, and a tick for each earlier step plus the haul.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HaulInput {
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

/// Pose after the walk home. The heading is the one the quit already set.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HaulOutput {
    pub x_m: f64,
    pub y_m: f64,
    pub heading_rad: f64,
    pub speed_mps: f64,
    pub remaining_m: f64,
    pub switch: bool,
}

/// Walks toward home only after a switch, from the pose the quit left.
pub fn patrol_haul(
    gate: &BatteryGateConfig,
    score: &SectorScorerConfig,
    inp: &HaulInput,
    next: &[SectorCandidate],
) -> Result<HaulOutput, String> {
    let quit = patrol_quit(
        gate,
        score,
        &QuitInput {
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
            radius_m: inp.radius_m,
            current_soc: inp.current_soc,
            headwind_factor: inp.headwind_factor,
        },
        next,
    )?;
    let home = evaluate_capture(&CaptureInput {
        pose: CapturePose {
            x_m: quit.x_m,
            y_m: quit.y_m,
        },
        target: CapturePose {
            x_m: inp.home_x_m,
            y_m: inp.home_y_m,
        },
        radius_m: inp.radius_m,
    })
    .map_err(str::to_string)?;
    if !quit.switch || home.distance_m == 0.0 {
        return Ok(HaulOutput {
            x_m: quit.x_m,
            y_m: quit.y_m,
            heading_rad: quit.heading_rad,
            speed_mps: 0.0,
            remaining_m: home.distance_m,
            switch: quit.switch,
        });
    }
    let speed_mps = patrol_pace(&PaceInput {
        remaining_m: home.distance_m,
        dt_s: inp.haul_dt_s,
        max_speed_mps: inp.max_speed_mps,
    })
    .map_err(str::to_string)?;
    let stepped = step_patrol_track(&TrackStepInput {
        pose: TrackPose {
            x_m: quit.x_m,
            y_m: quit.y_m,
        },
        target: TrackPose {
            x_m: inp.home_x_m,
            y_m: inp.home_y_m,
        },
        speed_mps,
        dt_s: inp.haul_dt_s,
    })
    .map_err(str::to_string)?;
    Ok(HaulOutput {
        x_m: stepped.pose.x_m,
        y_m: stepped.pose.y_m,
        heading_rad: quit.heading_rad,
        speed_mps,
        remaining_m: stepped.remaining_m,
        switch: quit.switch,
    })
}
