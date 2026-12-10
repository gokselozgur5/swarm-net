//! Closing speed of the walk home from the pose a switch left.

use crate::patrol_battery_gate::BatteryGateConfig;
use crate::patrol_closure::{evaluate_closure, ClosureInput, ClosurePose};
use crate::patrol_haul::{patrol_haul, HaulInput};
use crate::patrol_sector_scorer::{SectorCandidate, SectorScorerConfig};

/// Current pose, both targets, home, caps, and a tick for each earlier step plus the haul.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MoorInput {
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

/// The haul result, plus the closing speed of that homeward step.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MoorOutput {
    pub x_m: f64,
    pub y_m: f64,
    pub heading_rad: f64,
    pub speed_mps: f64,
    pub remaining_m: f64,
    pub switch: bool,
    pub closure_mps: f64,
}

/// Reads the closing speed of the step the haul just flew toward home.
pub fn patrol_moor(
    gate: &BatteryGateConfig,
    score: &SectorScorerConfig,
    inp: &MoorInput,
    next: &[SectorCandidate],
) -> Result<MoorOutput, String> {
    let hauled = patrol_haul(
        gate,
        score,
        &HaulInput {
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
            haul_dt_s: inp.haul_dt_s,
            radius_m: inp.radius_m,
            current_soc: inp.current_soc,
            headwind_factor: inp.headwind_factor,
        },
        next,
    )?;
    let (vx_mps, vy_mps) = if hauled.remaining_m == 0.0 || hauled.speed_mps == 0.0 {
        (0.0, 0.0)
    } else {
        let scale = hauled.speed_mps / hauled.remaining_m;
        (
            (inp.home_x_m - hauled.x_m) * scale,
            (inp.home_y_m - hauled.y_m) * scale,
        )
    };
    let closing = evaluate_closure(&ClosureInput {
        pose: ClosurePose {
            x_m: hauled.x_m,
            y_m: hauled.y_m,
        },
        target: ClosurePose {
            x_m: inp.home_x_m,
            y_m: inp.home_y_m,
        },
        vx_mps,
        vy_mps,
    })
    .map_err(str::to_string)?;
    Ok(MoorOutput {
        x_m: hauled.x_m,
        y_m: hauled.y_m,
        heading_rad: hauled.heading_rad,
        speed_mps: hauled.speed_mps,
        remaining_m: hauled.remaining_m,
        switch: hauled.switch,
        closure_mps: closing.closure_mps,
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

    fn sample(press_dt: f64, haul_dt: f64) -> MoorInput {
        MoorInput {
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
            dt_s: 2.0,
            next_dt_s: 1.0,
            catch_dt_s: 1.0,
            press_dt_s: press_dt,
            quit_dt_s: 1.0,
            haul_dt_s: haul_dt,
            radius_m: 1.0,
            current_soc: 0.80,
            headwind_factor: 1.0,
        }
    }

    #[test]
    fn a_homeward_step_closes_at_the_flown_speed() {
        let out = patrol_moor(&gate(), &score(), &sample(2.0, 1.0), &[juicy()]).unwrap();
        assert!(out.switch);
        assert!((out.x_m - 8.0).abs() < 1e-12);
        assert!((out.y_m - 6.0).abs() < 1e-12);
        assert!((out.speed_mps - 4.0).abs() < 1e-12);
        assert!((out.remaining_m - 6.0).abs() < 1e-12);
        assert!((out.closure_mps - 4.0).abs() < 1e-12);
        assert!((out.heading_rad - (FRAC_PI_2 - 1.0)).abs() < 1e-12);
    }

    #[test]
    fn a_shortfall_closes_at_zero() {
        let out = patrol_moor(&gate(), &score(), &sample(1.0, 0.0), &[juicy()]).unwrap();
        assert!(!out.switch);
        assert!((out.y_m - 8.0).abs() < 1e-12);
        assert!((out.speed_mps - 0.0).abs() < 1e-12);
        assert!((out.closure_mps - 0.0).abs() < 1e-12);
    }

    #[test]
    fn an_arrival_home_closes_at_zero() {
        let out = patrol_moor(&gate(), &score(), &sample(2.0, 4.0), &[juicy()]).unwrap();
        assert!(out.switch);
        assert!((out.x_m - 8.0).abs() < 1e-12);
        assert!((out.y_m - 0.0).abs() < 1e-12);
        assert!((out.remaining_m - 0.0).abs() < 1e-12);
        assert!((out.closure_mps - 0.0).abs() < 1e-12);
    }
}
