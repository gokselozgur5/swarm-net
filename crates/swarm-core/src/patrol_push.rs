//! One more step along the order that just left home.

use crate::patrol_battery_gate::BatteryGateConfig;
use crate::patrol_bear::{patrol_bear, BearInput};
use crate::patrol_pace::{patrol_pace, PaceInput};
use crate::patrol_sector_scorer::{SectorCandidate, SectorScorerConfig};
use crate::patrol_track_step::{step_patrol_track, TrackPose, TrackStepInput};

/// Current pose, both old targets, home, the new order, caps, and a tick for this step.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PushInput {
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
    pub push_dt_s: f64,
    pub radius_m: f64,
    pub current_soc: f64,
    pub headwind_factor: f64,
}

/// Pose after the extra step. The heading is the one the bear already set.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PushOutput {
    pub x_m: f64,
    pub y_m: f64,
    pub heading_rad: f64,
    pub applied_rad: f64,
    pub speed_mps: f64,
    pub remaining_m: f64,
    pub departed: bool,
}

/// Takes one more step along the new order only while that departure is still short.
pub fn patrol_push(
    gate: &BatteryGateConfig,
    score: &SectorScorerConfig,
    inp: &PushInput,
    next: &[SectorCandidate],
) -> Result<PushOutput, String> {
    let borne = patrol_bear(
        gate,
        score,
        &BearInput {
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
            bear_rate_rad_s: inp.bear_rate_rad_s,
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
            radius_m: inp.radius_m,
            current_soc: inp.current_soc,
            headwind_factor: inp.headwind_factor,
        },
        next,
    )?;
    if !borne.departed || borne.speed_mps == 0.0 || borne.remaining_m == 0.0 {
        return Ok(PushOutput {
            x_m: borne.x_m,
            y_m: borne.y_m,
            heading_rad: borne.heading_rad,
            applied_rad: borne.applied_rad,
            speed_mps: borne.speed_mps,
            remaining_m: borne.remaining_m,
            departed: borne.departed,
        });
    }
    let speed_mps = patrol_pace(&PaceInput {
        remaining_m: borne.remaining_m,
        dt_s: inp.push_dt_s,
        max_speed_mps: inp.max_speed_mps,
    })
    .map_err(str::to_string)?;
    let stepped = step_patrol_track(&TrackStepInput {
        pose: TrackPose {
            x_m: borne.x_m,
            y_m: borne.y_m,
        },
        target: TrackPose {
            x_m: inp.depart_x_m,
            y_m: inp.depart_y_m,
        },
        speed_mps,
        dt_s: inp.push_dt_s,
    })
    .map_err(str::to_string)?;
    Ok(PushOutput {
        x_m: stepped.pose.x_m,
        y_m: stepped.pose.y_m,
        heading_rad: borne.heading_rad,
        applied_rad: borne.applied_rad,
        speed_mps,
        remaining_m: stepped.remaining_m,
        departed: borne.departed,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::FRAC_PI_2;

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
        haul_dt: f64,
        inch_dt: f64,
        nest_dt: f64,
        depart_x: f64,
        depart_dt: f64,
        push_dt: f64,
    ) -> PushInput {
        PushInput {
            x_m: 0.0,
            y_m: 0.0,
            target_x_m: 10.0,
            target_y_m: 0.0,
            next_x_m: 8.0,
            next_y_m: 10.0,
            home_x_m: 8.0,
            home_y_m: 0.0,
            depart_x_m: depart_x,
            depart_y_m: 0.0,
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
            dt_s: 2.0,
            next_dt_s: 1.0,
            catch_dt_s: 1.0,
            press_dt_s: press_dt,
            quit_dt_s: 1.0,
            haul_dt_s: haul_dt,
            true_dt_s: 1.0,
            inch_dt_s: inch_dt,
            steady_dt_s: 1.0,
            nest_dt_s: nest_dt,
            depart_dt_s: depart_dt,
            bear_dt_s: 1.0,
            push_dt_s: push_dt,
            radius_m: 1.0,
            current_soc: 0.80,
            headwind_factor: 1.0,
        }
    }

    #[test]
    fn a_short_outbound_leg_takes_one_more_step() {
        let out = patrol_push(
            &gate(),
            &score(),
            &sample(2.0, 1.0, 1.0, 1.0, 18.0, 1.0, 1.0),
            &[juicy()],
        )
        .unwrap();
        assert!(out.departed);
        assert!((out.x_m - 16.0).abs() < 1e-12);
        assert!((out.y_m - 0.0).abs() < 1e-12);
        assert!((out.speed_mps - 4.0).abs() < 1e-12);
        assert!((out.remaining_m - 2.0).abs() < 1e-12);
        assert!((out.applied_rad - (2.0 - FRAC_PI_2)).abs() < 1e-12);
        assert!(out.heading_rad.abs() < 1e-12);
    }

    #[test]
    fn a_refused_leg_stays_on_home() {
        let out = patrol_push(
            &gate(),
            &score(),
            &sample(2.0, 1.0, 1.0, 1.0, 608.0, 0.0, 0.0),
            &[juicy()],
        )
        .unwrap();
        assert!(!out.departed);
        assert!((out.x_m - 8.0).abs() < 1e-12);
        assert!((out.y_m - 0.0).abs() < 1e-12);
        assert!((out.heading_rad - (FRAC_PI_2 - 3.0)).abs() < 1e-12);
    }

    #[test]
    fn a_shortfall_stays_and_accepts_a_zero_push() {
        let out = patrol_push(
            &gate(),
            &score(),
            &sample(1.0, 0.0, 0.0, 0.0, 18.0, 0.0, 0.0),
            &[juicy()],
        )
        .unwrap();
        assert!(!out.departed);
        assert!((out.y_m - 8.0).abs() < 1e-12);
        assert!((out.speed_mps - 0.0).abs() < 1e-12);
        assert!((out.heading_rad - FRAC_PI_2).abs() < 1e-12);
    }

    #[test]
    fn a_zero_push_on_a_live_leg_is_rejected() {
        let err = patrol_push(
            &gate(),
            &score(),
            &sample(2.0, 1.0, 1.0, 1.0, 18.0, 1.0, 0.0),
            &[juicy()],
        )
        .unwrap_err();
        assert!(err.contains("dt_s"));
    }
}
