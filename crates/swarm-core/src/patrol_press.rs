//! One more step along the leg after the nose has caught it.

use crate::patrol_battery_gate::BatteryGateConfig;
use crate::patrol_capture::{evaluate_capture, CaptureInput, CapturePose};
use crate::patrol_catch::{patrol_catch, CatchInput};
use crate::patrol_pace::{patrol_pace, PaceInput};
use crate::patrol_time_to_go::{patrol_time_to_go, TimeToGoInput};
use crate::patrol_track_step::{step_patrol_track, TrackPose, TrackStepInput};

/// Current pose, both targets, home, caps, and a tick for the walk, the yaw, and this step.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PressInput {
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

/// Pose after the extra step. The heading is the one the catch already set.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PressOutput {
    pub x_m: f64,
    pub y_m: f64,
    pub heading_rad: f64,
    pub speed_mps: f64,
    pub remaining_m: f64,
    pub captured: bool,
    pub eta_s: f64,
    pub took_new: bool,
}

/// Steps along the caught leg when that leg was actually flown. The heading stays.
pub fn patrol_press(cfg: &BatteryGateConfig, inp: &PressInput) -> Result<PressOutput, String> {
    let caught = patrol_catch(
        cfg,
        &CatchInput {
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
            radius_m: inp.radius_m,
            current_soc: inp.current_soc,
            headwind_factor: inp.headwind_factor,
        },
    )?;
    let (aim_x, aim_y) = if caught.took_new {
        (inp.next_x_m, inp.next_y_m)
    } else {
        (inp.target_x_m, inp.target_y_m)
    };
    if caught.speed_mps == 0.0 || caught.remaining_m == 0.0 {
        let here = evaluate_capture(&CaptureInput {
            pose: CapturePose {
                x_m: caught.x_m,
                y_m: caught.y_m,
            },
            target: CapturePose {
                x_m: aim_x,
                y_m: aim_y,
            },
            radius_m: inp.radius_m,
        })
        .map_err(str::to_string)?;
        return Ok(PressOutput {
            x_m: caught.x_m,
            y_m: caught.y_m,
            heading_rad: caught.heading_rad,
            speed_mps: 0.0,
            remaining_m: caught.remaining_m,
            captured: here.captured,
            eta_s: 0.0,
            took_new: caught.took_new,
        });
    }
    let speed_mps = patrol_pace(&PaceInput {
        remaining_m: caught.remaining_m,
        dt_s: inp.press_dt_s,
        max_speed_mps: inp.max_speed_mps,
    })
    .map_err(str::to_string)?;
    let stepped = step_patrol_track(&TrackStepInput {
        pose: TrackPose {
            x_m: caught.x_m,
            y_m: caught.y_m,
        },
        target: TrackPose {
            x_m: aim_x,
            y_m: aim_y,
        },
        speed_mps,
        dt_s: inp.press_dt_s,
    })
    .map_err(str::to_string)?;
    let here = evaluate_capture(&CaptureInput {
        pose: CapturePose {
            x_m: stepped.pose.x_m,
            y_m: stepped.pose.y_m,
        },
        target: CapturePose {
            x_m: aim_x,
            y_m: aim_y,
        },
        radius_m: inp.radius_m,
    })
    .map_err(str::to_string)?;
    let eta_s = patrol_time_to_go(&TimeToGoInput {
        remaining_m: stepped.remaining_m,
        speed_mps,
    })
    .map_err(str::to_string)?;
    Ok(PressOutput {
        x_m: stepped.pose.x_m,
        y_m: stepped.pose.y_m,
        heading_rad: caught.heading_rad,
        speed_mps,
        remaining_m: stepped.remaining_m,
        captured: here.captured,
        eta_s,
        took_new: caught.took_new,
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
        press_dt: f64,
    ) -> PressInput {
        PressInput {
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
            press_dt_s: press_dt,
            radius_m: 1.0,
            current_soc: soc,
            headwind_factor: 1.0,
        }
    }

    #[test]
    fn the_extra_step_follows_the_new_leg_with_the_caught_heading() {
        let out = patrol_press(&cfg(), &sample(10.0, 8.0, 10.0, 0.0, 0.2, 0.80, 1.0)).unwrap();
        assert!(out.took_new);
        assert!((out.x_m - 8.0).abs() < 1e-12);
        assert!((out.y_m - 8.0).abs() < 1e-12);
        assert!((out.heading_rad - FRAC_PI_2).abs() < 1e-12);
        assert!((out.speed_mps - 4.0).abs() < 1e-12);
        assert!((out.remaining_m - 2.0).abs() < 1e-12);
        assert!((out.eta_s - 0.5).abs() < 1e-12);
        assert!(!out.captured);
    }

    #[test]
    fn the_extra_step_finishes_the_old_leg() {
        let out = patrol_press(&cfg(), &sample(10.0, 100.0, 0.0, 50.0, 0.2, 0.30, 1.0)).unwrap();
        assert!(!out.took_new);
        assert!((out.x_m - 10.0).abs() < 1e-12);
        assert!((out.y_m - 0.0).abs() < 1e-12);
        assert!((out.heading_rad - 0.0).abs() < 1e-12);
        assert!((out.speed_mps - 2.0).abs() < 1e-12);
        assert!((out.remaining_m - 0.0).abs() < 1e-12);
        assert!(out.captured);
    }

    #[test]
    fn a_hold_does_not_walk_and_accepts_a_zero_press_tick() {
        let out = patrol_press(&cfg(), &sample(100.0, 80.0, 0.0, 50.0, 0.2, 0.30, 0.0)).unwrap();
        assert!(!out.took_new);
        assert!((out.x_m - 0.0).abs() < 1e-12);
        assert!((out.heading_rad - 0.0).abs() < 1e-12);
        assert!((out.speed_mps - 0.0).abs() < 1e-12);
        assert!((out.remaining_m - 100.0).abs() < 1e-12);
        assert!(!out.captured);
    }

    #[test]
    fn a_zero_press_tick_on_a_live_leg_is_rejected() {
        let err = patrol_press(&cfg(), &sample(10.0, 8.0, 10.0, 0.0, 0.2, 0.80, 0.0)).unwrap_err();
        assert!(err.contains("dt_s"));
    }
}
