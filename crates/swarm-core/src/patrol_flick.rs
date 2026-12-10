//! Snap the remainder of the order that left the filed station.

use crate::patrol_battery_gate::BatteryGateConfig;
use crate::patrol_flat::{patrol_flat, FlatInput};
use crate::patrol_pace::{patrol_pace, PaceInput};
use crate::patrol_sector_scorer::{SectorCandidate, SectorScorerConfig};
use crate::patrol_track_step::{step_patrol_track, TrackPose, TrackStepInput};

/// Current pose, the orders already flown, the next order, caps, and a tick for each step.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FlickInput {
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
    pub radius_m: f64,
    pub current_soc: f64,
    pub headwind_factor: f64,
}

/// The pose after the remainder of that order snaps onto the target.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FlickOutput {
    pub x_m: f64,
    pub y_m: f64,
    pub heading_rad: f64,
    pub applied_rad: f64,
    pub speed_mps: f64,
    pub remaining_m: f64,
    pub fired: bool,
}

/// Snaps the remainder of the order the flat just measured, from that pose.
pub fn patrol_flick(
    gate: &BatteryGateConfig,
    score: &SectorScorerConfig,
    inp: &FlickInput,
    next: &[SectorCandidate],
) -> Result<FlickOutput, String> {
    let held = patrol_flat(
        gate,
        score,
        &FlatInput {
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
            radius_m: inp.radius_m,
            current_soc: inp.current_soc,
            headwind_factor: inp.headwind_factor,
        },
        next,
    )?;
    if !held.fired || held.speed_mps == 0.0 || held.remaining_m == 0.0 {
        return Ok(FlickOutput {
            x_m: held.x_m,
            y_m: held.y_m,
            heading_rad: held.heading_rad,
            applied_rad: held.applied_rad,
            speed_mps: held.speed_mps,
            remaining_m: held.remaining_m,
            fired: held.fired,
        });
    }
    let speed_mps = patrol_pace(&PaceInput {
        remaining_m: held.remaining_m,
        dt_s: inp.flick_dt_s,
        max_speed_mps: inp.max_speed_mps,
    })
    .map_err(str::to_string)?;
    let stepped = step_patrol_track(&TrackStepInput {
        pose: TrackPose {
            x_m: held.x_m,
            y_m: held.y_m,
        },
        target: TrackPose {
            x_m: inp.fire_x_m,
            y_m: inp.fire_y_m,
        },
        speed_mps,
        dt_s: inp.flick_dt_s,
    })
    .map_err(str::to_string)?;
    Ok(FlickOutput {
        x_m: stepped.pose.x_m,
        y_m: stepped.pose.y_m,
        heading_rad: held.heading_rad,
        applied_rad: held.applied_rad,
        speed_mps,
        remaining_m: stepped.remaining_m,
        fired: held.fired,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn gate() -> BatteryGateConfig {
        BatteryGateConfig {
            min_reserve_soc: 0.20,
            emergency_soc: 0.10,
            soc_per_meter: 0.001,
        }
    }

    fn score() -> SectorScorerConfig {
        SectorScorerConfig {
            staleness_weight: 2.0,
            priority_weight: 10.0,
            distance_penalty: 0.5,
        }
    }

    fn juicy() -> SectorCandidate {
        SectorCandidate {
            sector_id: 2,
            age_s: 10.0,
            priority: 10.0,
            distance_m: 1.0,
        }
    }

    fn sample(
        press_dt: f64,
        onward_x: f64,
        onward_dt: f64,
        extend_dt: f64,
        fetch_dt: f64,
        fire_x: f64,
        fire_dt: f64,
        flash_dt: f64,
        flick_dt: f64,
    ) -> FlickInput {
        FlickInput {
            x_m: 0.0,
            y_m: 0.0,
            target_x_m: 10.0,
            target_y_m: 0.0,
            next_x_m: 8.0,
            next_y_m: 10.0,
            home_x_m: 8.0,
            home_y_m: 0.0,
            depart_x_m: 18.0,
            depart_y_m: 0.0,
            onward_x_m: onward_x,
            onward_y_m: 0.0,
            fire_x_m: fire_x,
            fire_y_m: 0.0,
            hold_rad: 0.0,
            heading_rad: 0.2,
            max_speed_mps: 4.0,
            max_rate_rad_s: 1.0,
            catch_rate_rad_s: 1.0,
            quit_rate_rad_s: 1.0,
            true_rate_rad_s: 1.0,
            steady_rate_rad_s: 1.0,
            depart_rate_rad_s: 1.0,
            bear_rate_rad_s: 1.0,
            onward_rate_rad_s: 1.0,
            fire_rate_rad_s: 1.0,
            dt_s: 2.0,
            next_dt_s: 1.0,
            catch_dt_s: 1.0,
            press_dt_s: press_dt,
            quit_dt_s: 1.0,
            haul_dt_s: 1.0,
            true_dt_s: 1.0,
            inch_dt_s: 1.0,
            steady_dt_s: 1.0,
            nest_dt_s: 1.0,
            depart_dt_s: 1.0,
            bear_dt_s: 1.0,
            push_dt_s: 1.0,
            alight_dt_s: 1.0,
            onward_dt_s: onward_dt,
            extend_dt_s: extend_dt,
            fetch_dt_s: fetch_dt,
            fire_dt_s: fire_dt,
            flash_dt_s: flash_dt,
            flick_dt_s: flick_dt,
            radius_m: 1.0,
            current_soc: 0.80,
            headwind_factor: 1.0,
        }
    }

    #[test]
    fn the_remainder_snaps_onto_the_order() {
        let out = patrol_flick(
            &gate(),
            &score(),
            &sample(2.0, 28.0, 1.0, 1.0, 1.0, 38.0, 1.0, 1.0, 1.0),
            &[juicy()],
        )
        .unwrap();
        assert!(out.fired);
        assert!((out.x_m - 38.0).abs() < 1e-12);
        assert!((out.y_m - 0.0).abs() < 1e-12);
        assert!((out.speed_mps - 2.0).abs() < 1e-12);
        assert!((out.remaining_m - 0.0).abs() < 1e-12);
        assert!(out.heading_rad.abs() < 1e-12);
        assert!(out.applied_rad.abs() < 1e-12);
    }

    #[test]
    fn a_leg_that_does_not_fit_stays_on_the_filed_station() {
        let out = patrol_flick(
            &gate(),
            &score(),
            &sample(2.0, 28.0, 1.0, 1.0, 1.0, 608.0, 0.0, 0.0, 0.0),
            &[juicy()],
        )
        .unwrap();
        assert!(!out.fired);
        assert!((out.x_m - 28.0).abs() < 1e-12);
        assert!((out.speed_mps - 0.0).abs() < 1e-12);
    }

    #[test]
    fn a_shortfall_stays_and_accepts_a_zero_flick() {
        let mut held = sample(1.0, 28.0, 0.0, 0.0, 0.0, 38.0, 0.0, 0.0, 0.0);
        held.haul_dt_s = 0.0;
        held.inch_dt_s = 0.0;
        held.nest_dt_s = 0.0;
        held.depart_dt_s = 0.0;
        held.push_dt_s = 0.0;
        held.alight_dt_s = 0.0;
        let out = patrol_flick(&gate(), &score(), &held, &[juicy()]).unwrap();
        assert!(!out.fired);
        assert!((out.y_m - 8.0).abs() < 1e-12);
        assert!((out.speed_mps - 0.0).abs() < 1e-12);
    }

    #[test]
    fn a_zero_flick_on_a_live_remainder_is_rejected() {
        let err = patrol_flick(
            &gate(),
            &score(),
            &sample(2.0, 28.0, 1.0, 1.0, 1.0, 38.0, 1.0, 1.0, 0.0),
            &[juicy()],
        )
        .unwrap_err();
        assert!(err.contains("dt_s"));
    }
}
