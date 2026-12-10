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
        bear_rate: f64,
        bear_dt: f64,
    ) -> BearInput {
        BearInput {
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
            bear_rate_rad_s: bear_rate,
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
            bear_dt_s: bear_dt,
            radius_m: 1.0,
            current_soc: 0.80,
            headwind_factor: 1.0,
        }
    }

    #[test]
    fn the_nose_finishes_onto_the_order_that_left_home() {
        let out = patrol_bear(
            &gate(),
            &score(),
            &sample(2.0, 1.0, 1.0, 1.0, 18.0, 1.0, 1.0, 1.0),
            &[juicy()],
        )
        .unwrap();
        assert!(out.departed);
        assert!((out.x_m - 12.0).abs() < 1e-12);
        assert!((out.y_m - 0.0).abs() < 1e-12);
        assert!((out.closure_mps - 4.0).abs() < 1e-12);
        assert!((out.applied_rad - (2.0 - FRAC_PI_2)).abs() < 1e-12);
        assert!(out.heading_rad.abs() < 1e-12);
    }

    #[test]
    fn a_refused_leg_keeps_the_home_heading() {
        let out = patrol_bear(
            &gate(),
            &score(),
            &sample(2.0, 1.0, 1.0, 1.0, 608.0, 0.0, 0.0, 0.0),
            &[juicy()],
        )
        .unwrap();
        assert!(!out.departed);
        assert!((out.x_m - 8.0).abs() < 1e-12);
        assert!((out.applied_rad - 0.0).abs() < 1e-12);
        assert!((out.heading_rad - (FRAC_PI_2 - 3.0)).abs() < 1e-12);
    }

    #[test]
    fn a_shortfall_keeps_its_heading() {
        let out = patrol_bear(
            &gate(),
            &score(),
            &sample(1.0, 0.0, 0.0, 0.0, 18.0, 0.0, 0.0, 0.0),
            &[juicy()],
        )
        .unwrap();
        assert!(!out.departed);
        assert!((out.y_m - 8.0).abs() < 1e-12);
        assert!((out.applied_rad - 0.0).abs() < 1e-12);
        assert!((out.heading_rad - FRAC_PI_2).abs() < 1e-12);
    }

    #[test]
    fn a_zero_bear_rate_on_a_live_departure_is_rejected() {
        let err = patrol_bear(
            &gate(),
            &score(),
            &sample(2.0, 1.0, 1.0, 1.0, 18.0, 1.0, 0.0, 1.0),
            &[juicy()],
        )
        .unwrap_err();
        assert!(err.contains("max_rate"));
    }
}
