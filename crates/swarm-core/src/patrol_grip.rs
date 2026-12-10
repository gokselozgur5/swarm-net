//! Yaw toward home only when neither the new order nor the old leg can be walked.

use crate::patrol_battery_gate::BatteryGateConfig;
use crate::patrol_stick::{patrol_stick, StickInput};
use crate::patrol_turn::{patrol_turn, TurnInput};

/// Current pose, both targets, home, caps, and the battery reading.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GripInput {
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

/// The stick result, with a home yaw only when nothing was walked.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GripOutput {
    pub x_m: f64,
    pub y_m: f64,
    pub heading_rad: f64,
    pub applied_rad: f64,
    pub speed_mps: f64,
    pub remaining_m: f64,
    pub captured: bool,
    pub eta_s: f64,
    pub took_new: bool,
}

/// Keeps a walked heading. Yaws toward home only when nothing was walked.
pub fn patrol_grip(cfg: &BatteryGateConfig, inp: &GripInput) -> Result<GripOutput, String> {
    let stuck = patrol_stick(
        cfg,
        &StickInput {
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
    let held = !stuck.took_new && stuck.speed_mps == 0.0 && !stuck.captured;
    if !held {
        return Ok(GripOutput {
            x_m: stuck.x_m,
            y_m: stuck.y_m,
            heading_rad: stuck.heading_rad,
            applied_rad: stuck.applied_rad,
            speed_mps: stuck.speed_mps,
            remaining_m: stuck.remaining_m,
            captured: stuck.captured,
            eta_s: stuck.eta_s,
            took_new: stuck.took_new,
        });
    }
    let turned = patrol_turn(&TurnInput {
        x_m: stuck.x_m,
        y_m: stuck.y_m,
        target_x_m: inp.home_x_m,
        target_y_m: inp.home_y_m,
        hold_rad: inp.hold_rad,
        heading_rad: stuck.heading_rad,
        max_rate_rad_s: inp.max_rate_rad_s,
        dt_s: inp.dt_s,
    })?;
    Ok(GripOutput {
        x_m: stuck.x_m,
        y_m: stuck.y_m,
        heading_rad: turned.heading_rad,
        applied_rad: turned.applied_rad,
        speed_mps: stuck.speed_mps,
        remaining_m: stuck.remaining_m,
        captured: stuck.captured,
        eta_s: stuck.eta_s,
        took_new: stuck.took_new,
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
        radius: f64,
        soc: f64,
        rate: f64,
    ) -> GripInput {
        GripInput {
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
            max_rate_rad_s: rate,
            dt_s: 2.0,
            next_dt_s: 1.0,
            radius_m: radius,
            current_soc: soc,
            headwind_factor: 1.0,
        }
    }

    #[test]
    fn a_taken_order_keeps_its_heading() {
        let out = patrol_grip(&cfg(), &sample(10.0, 8.0, 10.0, 0.0, 0.2, 1.0, 0.80, 1.0)).unwrap();
        assert!(out.took_new);
        assert!((out.x_m - 8.0).abs() < 1e-12);
        assert!((out.y_m - 4.0).abs() < 1e-12);
        assert!((out.heading_rad - 1.0).abs() < 1e-12);
    }

    #[test]
    fn a_kept_leg_does_not_yaw_home() {
        let out =
            patrol_grip(&cfg(), &sample(10.0, 100.0, 0.0, 50.0, 0.2, 1.0, 0.30, 1.0)).unwrap();
        assert!(!out.took_new);
        assert!((out.x_m - 8.0).abs() < 1e-12);
        assert!((out.heading_rad - 0.0).abs() < 1e-12);
        assert!((out.applied_rad + 0.2).abs() < 1e-12);
    }

    #[test]
    fn a_hold_inside_the_old_radius_does_not_yaw_home() {
        let out = patrol_grip(&cfg(), &sample(3.0, 100.0, 0.0, 50.0, 0.2, 4.0, 0.30, 1.0)).unwrap();
        assert!(!out.took_new);
        assert!(out.captured);
        assert!((out.speed_mps - 0.0).abs() < 1e-12);
        assert!((out.heading_rad - 0.0).abs() < 1e-12);
    }

    #[test]
    fn neither_order_yaws_toward_home() {
        let out =
            patrol_grip(&cfg(), &sample(100.0, 80.0, 0.0, 50.0, 0.0, 1.0, 0.30, 1.0)).unwrap();
        assert!(!out.took_new);
        assert!((out.x_m - 0.0).abs() < 1e-12);
        assert!((out.heading_rad - FRAC_PI_2).abs() < 1e-12);
        assert!((out.applied_rad - FRAC_PI_2).abs() < 1e-12);
    }

    #[test]
    fn a_zero_rate_on_that_yaw_is_rejected() {
        let err =
            patrol_grip(&cfg(), &sample(100.0, 80.0, 0.0, 50.0, 0.0, 1.0, 0.30, 0.0)).unwrap_err();
        assert!(err.contains("max_rate"));
    }
}
