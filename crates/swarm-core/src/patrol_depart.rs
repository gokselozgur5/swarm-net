//! A new order leaves from the pose at home, not from the origin.

use crate::patrol_battery_gate::{BatteryGateConfig, PatrolBatteryDecision};
use crate::patrol_capture::{evaluate_capture, CaptureInput, CapturePose};
use crate::patrol_dash::{patrol_dash, DashInput};
use crate::patrol_roost::{patrol_roost, RoostInput};
use crate::patrol_round_trip::{evaluate_round_trip, RoundTripInput};
use crate::patrol_sector_scorer::{SectorCandidate, SectorScorerConfig};

/// Current pose, both old targets, home, the new order, caps, and a tick for each step.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DepartInput {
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
    pub radius_m: f64,
    pub current_soc: f64,
    pub headwind_factor: f64,
}

/// Pose after the first step of the new order, or the home pose when it stays.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DepartOutput {
    pub x_m: f64,
    pub y_m: f64,
    pub heading_rad: f64,
    pub applied_rad: f64,
    pub speed_mps: f64,
    pub remaining_m: f64,
    pub departed: bool,
}

/// Leaves home on the new order only after the station is handed and the leg fits.
pub fn patrol_depart(
    gate: &BatteryGateConfig,
    score: &SectorScorerConfig,
    inp: &DepartInput,
    next: &[SectorCandidate],
) -> Result<DepartOutput, String> {
    let roost = patrol_roost(
        gate,
        score,
        &RoostInput {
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
            steady_rate_rad_s: inp.steady_rate_rad_s,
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
            radius_m: inp.radius_m,
            current_soc: inp.current_soc,
            headwind_factor: inp.headwind_factor,
        },
        next,
    )?;
    if !roost.switch {
        return Ok(DepartOutput {
            x_m: roost.x_m,
            y_m: roost.y_m,
            heading_rad: roost.heading_rad,
            applied_rad: 0.0,
            speed_mps: 0.0,
            remaining_m: roost.remaining_m,
            departed: false,
        });
    }
    let pose = CapturePose {
        x_m: roost.x_m,
        y_m: roost.y_m,
    };
    let leg = evaluate_capture(&CaptureInput {
        pose,
        target: CapturePose {
            x_m: inp.depart_x_m,
            y_m: inp.depart_y_m,
        },
        radius_m: inp.radius_m,
    })
    .map_err(str::to_string)?;
    let home = evaluate_capture(&CaptureInput {
        pose,
        target: CapturePose {
            x_m: inp.home_x_m,
            y_m: inp.home_y_m,
        },
        radius_m: inp.radius_m,
    })
    .map_err(str::to_string)?;
    let trip = evaluate_round_trip(
        gate,
        &RoundTripInput {
            leg_m: leg.distance_m,
            home_m: home.distance_m,
            current_soc: inp.current_soc,
            headwind_factor: inp.headwind_factor,
        },
    )
    .map_err(str::to_string)?;
    if trip.decision != PatrolBatteryDecision::ContinuePatrol {
        return Ok(DepartOutput {
            x_m: roost.x_m,
            y_m: roost.y_m,
            heading_rad: roost.heading_rad,
            applied_rad: 0.0,
            speed_mps: 0.0,
            remaining_m: roost.remaining_m,
            departed: false,
        });
    }
    let dashed = patrol_dash(&DashInput {
        x_m: roost.x_m,
        y_m: roost.y_m,
        target_x_m: inp.depart_x_m,
        target_y_m: inp.depart_y_m,
        hold_rad: inp.hold_rad,
        heading_rad: roost.heading_rad,
        max_speed_mps: inp.max_speed_mps,
        max_rate_rad_s: inp.depart_rate_rad_s,
        dt_s: inp.depart_dt_s,
        radius_m: inp.radius_m,
    })?;
    Ok(DepartOutput {
        x_m: dashed.x_m,
        y_m: dashed.y_m,
        heading_rad: dashed.heading_rad,
        applied_rad: dashed.applied_rad,
        speed_mps: dashed.speed_mps,
        remaining_m: dashed.remaining_m,
        departed: true,
    })
}
