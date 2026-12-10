//! An arrival yaws toward home. A shortfall keeps the heading it already has.

use crate::patrol_battery_gate::BatteryGateConfig;
use crate::patrol_dock::{patrol_dock, DockInput};
use crate::patrol_sector_scorer::{SectorCandidate, SectorScorerConfig};
use crate::patrol_turn::{patrol_turn, TurnInput};

/// Current pose, both targets, home, caps, and a tick for the walk, the yaw, the step, and the quit.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct QuitInput {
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
    pub radius_m: f64,
    pub current_soc: f64,
    pub headwind_factor: f64,
}

/// The dock result, plus the yaw toward home when that step switched.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct QuitOutput {
    pub x_m: f64,
    pub y_m: f64,
    pub heading_rad: f64,
    pub applied_rad: f64,
    pub closure_mps: f64,
    pub took_new: bool,
    pub switch: bool,
}

/// Docks, then yaws toward home only when that step switched.
pub fn patrol_quit(
    gate: &BatteryGateConfig,
    score: &SectorScorerConfig,
    inp: &QuitInput,
    next: &[SectorCandidate],
) -> Result<QuitOutput, String> {
    let docked = patrol_dock(
        gate,
        score,
        &DockInput {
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
        next,
    )?;
    let (heading_rad, applied_rad) = if docked.switch {
        let turned = patrol_turn(&TurnInput {
            x_m: docked.x_m,
            y_m: docked.y_m,
            target_x_m: inp.home_x_m,
            target_y_m: inp.home_y_m,
            hold_rad: inp.hold_rad,
            heading_rad: docked.heading_rad,
            max_rate_rad_s: inp.quit_rate_rad_s,
            dt_s: inp.quit_dt_s,
        })?;
        (turned.heading_rad, turned.applied_rad)
    } else {
        (docked.heading_rad, 0.0)
    };
    Ok(QuitOutput {
        x_m: docked.x_m,
        y_m: docked.y_m,
        heading_rad,
        applied_rad,
        closure_mps: docked.closure_mps,
        took_new: docked.took_new,
        switch: docked.switch,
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
        target_x: f64,
        next_x: f64,
        next_y: f64,
        home_y: f64,
        soc: f64,
        press_dt: f64,
        quit_rate: f64,
    ) -> QuitInput {
        QuitInput {
            x_m: 0.0,
            y_m: 0.0,
            target_x_m: target_x,
            target_y_m: 0.0,
            next_x_m: next_x,
            next_y_m: next_y,
            home_x_m: 0.0,
            home_y_m: home_y,
            hold_rad: 0.0,
            heading_rad: 0.2,
            max_speed_mps: 4.0,
            max_rate_rad_s: 1.0,
            catch_rate_rad_s: 1.0,
            quit_rate_rad_s: quit_rate,
            dt_s: 2.0,
            next_dt_s: 1.0,
            catch_dt_s: 1.0,
            press_dt_s: press_dt,
            quit_dt_s: 1.0,
            radius_m: 1.0,
            current_soc: soc,
            headwind_factor: 1.0,
        }
    }

    #[test]
    fn a_shortfall_keeps_its_heading_without_a_quit_rate() {
        let out = patrol_quit(
            &gate(),
            &score(),
            &sample(10.0, 8.0, 10.0, 0.0, 0.80, 1.0, 0.0),
            &[juicy()],
        )
        .unwrap();
        assert!(out.took_new);
        assert!(!out.switch);
        assert!((out.y_m - 8.0).abs() < 1e-12);
        assert!((out.closure_mps - 4.0).abs() < 1e-12);
        assert!((out.applied_rad - 0.0).abs() < 1e-12);
        assert!((out.heading_rad - FRAC_PI_2).abs() < 1e-12);
    }

    #[test]
    fn an_arrival_yaws_toward_home_in_place() {
        let out = patrol_quit(
            &gate(),
            &score(),
            &sample(10.0, 8.0, 10.0, 0.0, 0.80, 2.0, 1.0),
            &[juicy()],
        )
        .unwrap();
        assert!(out.switch);
        assert!((out.x_m - 8.0).abs() < 1e-12);
        assert!((out.y_m - 10.0).abs() < 1e-12);
        assert!((out.closure_mps - 0.0).abs() < 1e-12);
        assert!((out.applied_rad - 1.0).abs() < 1e-12);
        assert!((out.heading_rad - (FRAC_PI_2 + 1.0)).abs() < 1e-12);
    }

    #[test]
    fn a_hold_does_not_yaw() {
        let out = patrol_quit(
            &gate(),
            &score(),
            &sample(100.0, 80.0, 0.0, 50.0, 0.30, 1.0, 0.0),
            &[juicy()],
        )
        .unwrap();
        assert!(!out.switch);
        assert!((out.x_m - 0.0).abs() < 1e-12);
        assert!((out.applied_rad - 0.0).abs() < 1e-12);
        assert!((out.heading_rad - 0.0).abs() < 1e-12);
    }

    #[test]
    fn a_zero_quit_rate_on_an_arrival_is_rejected() {
        let err = patrol_quit(
            &gate(),
            &score(),
            &sample(10.0, 8.0, 10.0, 0.0, 0.80, 2.0, 0.0),
            &[juicy()],
        )
        .unwrap_err();
        assert!(err.contains("max_rate"));
    }
}
