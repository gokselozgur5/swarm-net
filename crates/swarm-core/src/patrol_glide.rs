//! Closing speed of the step taken after the nose caught the leg.

use crate::patrol_battery_gate::BatteryGateConfig;
use crate::patrol_closure::{evaluate_closure, ClosureInput, ClosurePose};
use crate::patrol_press::{patrol_press, PressInput};

/// Current pose, both targets, home, caps, and a tick for the walk, the yaw, and the step.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GlideInput {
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
    pub dt_s: f64,
    pub next_dt_s: f64,
    pub catch_dt_s: f64,
    pub press_dt_s: f64,
    pub radius_m: f64,
    pub current_soc: f64,
    pub headwind_factor: f64,
}

/// The press result, plus the closing speed of the step it just flew.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GlideOutput {
    pub x_m: f64,
    pub y_m: f64,
    pub heading_rad: f64,
    pub speed_mps: f64,
    pub remaining_m: f64,
    pub captured: bool,
    pub took_new: bool,
    pub closure_mps: f64,
}

/// Presses the caught leg, then reads the closing speed of that step.
pub fn patrol_glide(cfg: &BatteryGateConfig, inp: &GlideInput) -> Result<GlideOutput, String> {
    let pressed = patrol_press(
        cfg,
        &PressInput {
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
    )?;
    let (aim_x, aim_y) = if pressed.took_new {
        (inp.next_x_m, inp.next_y_m)
    } else {
        (inp.target_x_m, inp.target_y_m)
    };
    let (vx_mps, vy_mps) = if pressed.remaining_m == 0.0 || pressed.speed_mps == 0.0 {
        (0.0, 0.0)
    } else {
        let scale = pressed.speed_mps / pressed.remaining_m;
        ((aim_x - pressed.x_m) * scale, (aim_y - pressed.y_m) * scale)
    };
    let closing = evaluate_closure(&ClosureInput {
        pose: ClosurePose {
            x_m: pressed.x_m,
            y_m: pressed.y_m,
        },
        target: ClosurePose {
            x_m: aim_x,
            y_m: aim_y,
        },
        vx_mps,
        vy_mps,
    })
    .map_err(str::to_string)?;
    Ok(GlideOutput {
        x_m: pressed.x_m,
        y_m: pressed.y_m,
        heading_rad: pressed.heading_rad,
        speed_mps: pressed.speed_mps,
        remaining_m: pressed.remaining_m,
        captured: pressed.captured,
        took_new: pressed.took_new,
        closure_mps: closing.closure_mps,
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
    ) -> GlideInput {
        GlideInput {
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
            catch_rate_rad_s: 1.0,
            dt_s: 2.0,
            next_dt_s: 1.0,
            catch_dt_s: 1.0,
            press_dt_s: 1.0,
            radius_m: 1.0,
            current_soc: soc,
            headwind_factor: 1.0,
        }
    }

    #[test]
    fn the_new_leg_closes_at_the_step_speed() {
        let out = patrol_glide(&cfg(), &sample(10.0, 8.0, 10.0, 0.0, 0.2, 0.80)).unwrap();
        assert!(out.took_new);
        assert!((out.x_m - 8.0).abs() < 1e-12);
        assert!((out.y_m - 8.0).abs() < 1e-12);
        assert!((out.heading_rad - FRAC_PI_2).abs() < 1e-12);
        assert!((out.speed_mps - 4.0).abs() < 1e-12);
        assert!((out.remaining_m - 2.0).abs() < 1e-12);
        assert!((out.closure_mps - 4.0).abs() < 1e-12);
        assert!(!out.captured);
    }

    #[test]
    fn finishing_the_old_leg_closes_at_zero() {
        let out = patrol_glide(&cfg(), &sample(10.0, 100.0, 0.0, 50.0, 0.2, 0.30)).unwrap();
        assert!(!out.took_new);
        assert!((out.x_m - 10.0).abs() < 1e-12);
        assert!((out.remaining_m - 0.0).abs() < 1e-12);
        assert!(out.captured);
        assert!((out.closure_mps - 0.0).abs() < 1e-12);
    }

    #[test]
    fn a_hold_closes_at_zero() {
        let out = patrol_glide(&cfg(), &sample(100.0, 80.0, 0.0, 50.0, 0.2, 0.30)).unwrap();
        assert!(!out.took_new);
        assert!((out.x_m - 0.0).abs() < 1e-12);
        assert!((out.speed_mps - 0.0).abs() < 1e-12);
        assert!((out.closure_mps - 0.0).abs() < 1e-12);
    }
}
