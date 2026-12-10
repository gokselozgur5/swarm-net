//! The nose catches home again after the body has taken the extra step.

use crate::patrol_battery_gate::BatteryGateConfig;
use crate::patrol_creep::{patrol_creep, CreepInput};
use crate::patrol_sector_scorer::{SectorCandidate, SectorScorerConfig};
use crate::patrol_turn::{patrol_turn, TurnInput};

/// Current pose, both targets, home, caps, and a tick for each earlier step plus the nose.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SteadyInput {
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
    pub steady_rate_rad_s: f64,
    pub dt_s: f64,
    pub next_dt_s: f64,
    pub catch_dt_s: f64,
    pub press_dt_s: f64,
    pub quit_dt_s: f64,
    pub haul_dt_s: f64,
    pub true_dt_s: f64,
    pub inch_dt_s: f64,
    pub steady_dt_s: f64,
    pub radius_m: f64,
    pub current_soc: f64,
    pub headwind_factor: f64,
}

/// The creep result, plus the turn that brings the nose back onto home.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SteadyOutput {
    pub x_m: f64,
    pub y_m: f64,
    pub heading_rad: f64,
    pub applied_rad: f64,
    pub speed_mps: f64,
    pub remaining_m: f64,
    pub switch: bool,
    pub closure_mps: f64,
}

/// Turns the nose toward home only while the extra step is still short.
pub fn patrol_steady(
    gate: &BatteryGateConfig,
    score: &SectorScorerConfig,
    inp: &SteadyInput,
    next: &[SectorCandidate],
) -> Result<SteadyOutput, String> {
    let crept = patrol_creep(
        gate,
        score,
        &CreepInput {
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
    let (heading_rad, applied_rad) = if crept.speed_mps > 0.0 && crept.remaining_m > 0.0 {
        let turned = patrol_turn(&TurnInput {
            x_m: crept.x_m,
            y_m: crept.y_m,
            target_x_m: inp.home_x_m,
            target_y_m: inp.home_y_m,
            hold_rad: inp.hold_rad,
            heading_rad: crept.heading_rad,
            max_rate_rad_s: inp.steady_rate_rad_s,
            dt_s: inp.steady_dt_s,
        })?;
        (turned.heading_rad, turned.applied_rad)
    } else {
        (crept.heading_rad, 0.0)
    };
    Ok(SteadyOutput {
        x_m: crept.x_m,
        y_m: crept.y_m,
        heading_rad,
        applied_rad,
        speed_mps: crept.speed_mps,
        remaining_m: crept.remaining_m,
        switch: crept.switch,
        closure_mps: crept.closure_mps,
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
        steady_rate: f64,
        steady_dt: f64,
    ) -> SteadyInput {
        SteadyInput {
            x_m: 0.0,
            y_m: 0.0,
            target_x_m: 10.0,
            target_y_m: 0.0,
            next_x_m: 8.0,
            next_y_m: 10.0,
            home_x_m: 8.0,
            home_y_m: 0.0,
            hold_rad: 0.0,
            heading_rad: 0.2,
            max_speed_mps: 4.0,
            max_rate_rad_s: 1.0,
            catch_rate_rad_s: 1.0,
            quit_rate_rad_s: 1.0,
            true_rate_rad_s: 1.0,
            steady_rate_rad_s: steady_rate,
            dt_s: 2.0,
            next_dt_s: 1.0,
            catch_dt_s: 1.0,
            press_dt_s: press_dt,
            quit_dt_s: 1.0,
            haul_dt_s: haul_dt,
            true_dt_s: 1.0,
            inch_dt_s: inch_dt,
            steady_dt_s: steady_dt,
            radius_m: 1.0,
            current_soc: 0.80,
            headwind_factor: 1.0,
        }
    }

    #[test]
    fn the_nose_turns_toward_home_after_the_extra_step() {
        let out = patrol_steady(
            &gate(),
            &score(),
            &sample(2.0, 1.0, 1.0, 1.0, 1.0),
            &[juicy()],
        )
        .unwrap();
        assert!(out.switch);
        assert!((out.y_m - 2.0).abs() < 1e-12);
        assert!((out.closure_mps - 4.0).abs() < 1e-12);
        assert!((out.applied_rad - -1.0).abs() < 1e-12);
        assert!((out.heading_rad - (FRAC_PI_2 - 3.0)).abs() < 1e-12);
    }

    #[test]
    fn a_shortfall_keeps_its_heading() {
        let out = patrol_steady(
            &gate(),
            &score(),
            &sample(1.0, 0.0, 0.0, 0.0, 0.0),
            &[juicy()],
        )
        .unwrap();
        assert!(!out.switch);
        assert!((out.y_m - 8.0).abs() < 1e-12);
        assert!((out.applied_rad - 0.0).abs() < 1e-12);
        assert!((out.heading_rad - FRAC_PI_2).abs() < 1e-12);
    }

    #[test]
    fn an_arrival_home_keeps_the_quit_heading() {
        let out = patrol_steady(
            &gate(),
            &score(),
            &sample(2.0, 4.0, 0.0, 0.0, 0.0),
            &[juicy()],
        )
        .unwrap();
        assert!(out.switch);
        assert!((out.y_m - 0.0).abs() < 1e-12);
        assert!((out.applied_rad - 0.0).abs() < 1e-12);
        assert!((out.heading_rad - (FRAC_PI_2 - 1.0)).abs() < 1e-12);
    }

    #[test]
    fn a_zero_steady_rate_on_a_live_step_is_rejected() {
        let err = patrol_steady(
            &gate(),
            &score(),
            &sample(2.0, 1.0, 1.0, 0.0, 1.0),
            &[juicy()],
        )
        .unwrap_err();
        assert!(err.contains("max_rate"));
    }
}
