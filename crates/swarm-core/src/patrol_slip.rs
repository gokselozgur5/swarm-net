//! Signed heading still required to face the leg that was just walked.

use crate::patrol_battery_gate::BatteryGateConfig;
use crate::patrol_draft::{patrol_draft, DraftInput};
use crate::patrol_steer::{patrol_steer, SteerInput};

/// Current pose, the old target, the new target, home, caps, and the battery reading.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SlipInput {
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
    pub dt_s: f64,
    pub next_dt_s: f64,
    pub radius_m: f64,
    pub current_soc: f64,
    pub headwind_factor: f64,
}

/// The draft result, plus the signed heading still short of that leg.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SlipOutput {
    pub x_m: f64,
    pub y_m: f64,
    pub heading_rad: f64,
    pub speed_mps: f64,
    pub remaining_m: f64,
    pub captured: bool,
    pub took_new: bool,
    pub closure_mps: f64,
    pub slip_rad: f64,
}

/// Reads the walked leg, then the heading still short of that leg.
pub fn patrol_slip(cfg: &BatteryGateConfig, inp: &SlipInput) -> Result<SlipOutput, String> {
    let drafted = patrol_draft(
        cfg,
        &DraftInput {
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
            dt_s: inp.dt_s,
            next_dt_s: inp.next_dt_s,
            radius_m: inp.radius_m,
            current_soc: inp.current_soc,
            headwind_factor: inp.headwind_factor,
        },
    )?;
    let (aim_x, aim_y) = if drafted.took_new {
        (inp.next_x_m, inp.next_y_m)
    } else {
        (inp.target_x_m, inp.target_y_m)
    };
    let slip_rad = if drafted.remaining_m == 0.0 {
        0.0
    } else {
        patrol_steer(&SteerInput {
            x_m: drafted.x_m,
            y_m: drafted.y_m,
            target_x_m: aim_x,
            target_y_m: aim_y,
            hold_rad: inp.hold_rad,
            heading_rad: drafted.heading_rad,
        })?
        .error_rad
    };
    Ok(SlipOutput {
        x_m: drafted.x_m,
        y_m: drafted.y_m,
        heading_rad: drafted.heading_rad,
        speed_mps: drafted.speed_mps,
        remaining_m: drafted.remaining_m,
        captured: drafted.captured,
        took_new: drafted.took_new,
        closure_mps: drafted.closure_mps,
        slip_rad,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::FRAC_PI_2;

    fn cfg() -> BatteryGateConfig {
        BatteryGateConfig {
            min_reserve_soc: 0.20,
            emergency_soc: 0.10,
            soc_per_meter: 0.001,
        }
    }

    fn sample(
        target_x: f64,
        next_x: f64,
        next_y: f64,
        home_y: f64,
        heading: f64,
        soc: f64,
    ) -> SlipInput {
        SlipInput {
            x_m: 0.0,
            y_m: 0.0,
            target_x_m: target_x,
            target_y_m: 0.0,
            next_x_m: next_x,
            next_y_m: next_y,
            home_x_m: 0.0,
            home_y_m: home_y,
            hold_rad: 0.0,
            heading_rad: heading,
            max_speed_mps: 4.0,
            max_rate_rad_s: 1.0,
            dt_s: 2.0,
            next_dt_s: 1.0,
            radius_m: 1.0,
            current_soc: soc,
            headwind_factor: 1.0,
        }
    }

    #[test]
    fn a_taken_order_still_owes_the_uncapped_turn() {
        let out = patrol_slip(&cfg(), &sample(10.0, 8.0, 10.0, 0.0, 0.2, 0.80)).unwrap();
        assert!(out.took_new);
        assert!((out.heading_rad - 1.0).abs() < 1e-12);
        assert!((out.closure_mps - 4.0).abs() < 1e-12);
        assert!((out.slip_rad - (FRAC_PI_2 - 1.0)).abs() < 1e-12);
    }

    #[test]
    fn a_kept_leg_is_already_on_heading() {
        let out = patrol_slip(&cfg(), &sample(10.0, 100.0, 0.0, 50.0, 0.2, 0.30)).unwrap();
        assert!(!out.took_new);
        assert!((out.heading_rad - 0.0).abs() < 1e-12);
        assert!((out.closure_mps - 4.0).abs() < 1e-12);
        assert!((out.slip_rad - 0.0).abs() < 1e-12);
    }

    #[test]
    fn a_hold_keeps_the_heading_error_to_the_old_leg() {
        let out = patrol_slip(&cfg(), &sample(100.0, 80.0, 0.0, 50.0, 0.2, 0.30)).unwrap();
        assert!(!out.took_new);
        assert!((out.speed_mps - 0.0).abs() < 1e-12);
        assert!((out.closure_mps - 0.0).abs() < 1e-12);
        assert!((out.slip_rad + 0.2).abs() < 1e-12);
    }

    #[test]
    fn arrival_has_no_slip() {
        let out = patrol_slip(&cfg(), &sample(10.0, 8.0, 3.0, 0.0, 0.0, 0.80)).unwrap();
        assert!(out.took_new);
        assert!((out.remaining_m - 0.0).abs() < 1e-12);
        assert!((out.slip_rad - 0.0).abs() < 1e-12);
    }
}
