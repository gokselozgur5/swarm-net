//! The next tick yaws the remaining slip. The pose does not move.

use crate::patrol_battery_gate::BatteryGateConfig;
use crate::patrol_slip::{patrol_slip, SlipInput};
use crate::patrol_yaw_step::{step_patrol_yaw, YawStepInput};

/// Current pose, both targets, home, caps, the walk ticks, and the yaw tick.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CatchInput {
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
    pub radius_m: f64,
    pub current_soc: f64,
    pub headwind_factor: f64,
}

/// Pose left by the slip, plus the yaw that ate the remaining slip.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CatchOutput {
    pub x_m: f64,
    pub y_m: f64,
    pub heading_rad: f64,
    pub applied_rad: f64,
    pub speed_mps: f64,
    pub remaining_m: f64,
    pub took_new: bool,
    pub closure_mps: f64,
    pub slip_rad: f64,
}

/// Yaws the remaining slip on its own tick. The pose stays where the slip left it.
pub fn patrol_catch(cfg: &BatteryGateConfig, inp: &CatchInput) -> Result<CatchOutput, String> {
    let slipped = patrol_slip(
        cfg,
        &SlipInput {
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
    let (heading_rad, applied_rad) = if slipped.slip_rad == 0.0 {
        (slipped.heading_rad, 0.0)
    } else {
        let turned = step_patrol_yaw(&YawStepInput {
            heading_rad: slipped.heading_rad,
            error_rad: slipped.slip_rad,
            max_rate_rad_s: inp.catch_rate_rad_s,
            dt_s: inp.catch_dt_s,
        })?;
        (turned.heading_rad, turned.applied_rad)
    };
    Ok(CatchOutput {
        x_m: slipped.x_m,
        y_m: slipped.y_m,
        heading_rad,
        applied_rad,
        speed_mps: slipped.speed_mps,
        remaining_m: slipped.remaining_m,
        took_new: slipped.took_new,
        closure_mps: slipped.closure_mps,
        slip_rad: slipped.slip_rad,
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
        rate: f64,
        catch_rate: f64,
    ) -> CatchInput {
        CatchInput {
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
            catch_rate_rad_s: catch_rate,
            dt_s: 2.0,
            next_dt_s: 1.0,
            catch_dt_s: 1.0,
            radius_m: 1.0,
            current_soc: soc,
            headwind_factor: 1.0,
        }
    }

    #[test]
    fn the_next_tick_faces_the_new_leg_without_leaving_the_pose() {
        let out = patrol_catch(&cfg(), &sample(10.0, 8.0, 10.0, 0.0, 0.2, 0.80, 1.0, 1.0)).unwrap();
        assert!(out.took_new);
        assert!((out.x_m - 8.0).abs() < 1e-12);
        assert!((out.y_m - 4.0).abs() < 1e-12);
        assert!((out.slip_rad - (FRAC_PI_2 - 1.0)).abs() < 1e-12);
        assert!((out.applied_rad - (FRAC_PI_2 - 1.0)).abs() < 1e-12);
        assert!((out.heading_rad - FRAC_PI_2).abs() < 1e-12);
    }

    #[test]
    fn a_matched_heading_does_not_require_a_catch_rate() {
        let out =
            patrol_catch(&cfg(), &sample(100.0, 80.0, 0.0, 50.0, 0.0, 0.30, 0.0, 0.0)).unwrap();
        assert!(!out.took_new);
        assert!((out.x_m - 0.0).abs() < 1e-12);
        assert!((out.slip_rad - 0.0).abs() < 1e-12);
        assert!((out.applied_rad - 0.0).abs() < 1e-12);
        assert!((out.heading_rad - 0.0).abs() < 1e-12);
    }

    #[test]
    fn a_hold_yaws_the_old_error_in_place() {
        let out =
            patrol_catch(&cfg(), &sample(100.0, 80.0, 0.0, 50.0, 0.2, 0.30, 1.0, 1.0)).unwrap();
        assert!(!out.took_new);
        assert!((out.x_m - 0.0).abs() < 1e-12);
        assert!((out.slip_rad + 0.2).abs() < 1e-12);
        assert!((out.applied_rad + 0.2).abs() < 1e-12);
        assert!((out.heading_rad - 0.0).abs() < 1e-12);
    }

    #[test]
    fn a_zero_catch_rate_on_a_real_slip_is_rejected() {
        let err =
            patrol_catch(&cfg(), &sample(10.0, 8.0, 10.0, 0.0, 0.2, 0.80, 1.0, 0.0)).unwrap_err();
        assert!(err.contains("max_rate"));
    }
}
