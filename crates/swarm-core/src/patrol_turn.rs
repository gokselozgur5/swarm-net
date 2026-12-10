//! Aim from the current pose, then rate-limit the turn of the current heading.

use crate::patrol_steer::{patrol_steer, SteerInput};
use crate::patrol_yaw_step::{step_patrol_yaw, YawStepInput};

/// Pose, target, hold, heading, yaw-rate cap, and time step for one turn.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TurnInput {
    pub x_m: f64,
    pub y_m: f64,
    pub target_x_m: f64,
    pub target_y_m: f64,
    pub hold_rad: f64,
    pub heading_rad: f64,
    pub max_rate_rad_s: f64,
    pub dt_s: f64,
}

/// Aim, signed error, the turn applied, and the heading that results.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TurnOutput {
    pub aim_rad: f64,
    pub error_rad: f64,
    pub applied_rad: f64,
    pub heading_rad: f64,
}

/// Aims from the current pose, then advances the heading within the yaw-rate cap.
pub fn patrol_turn(inp: &TurnInput) -> Result<TurnOutput, String> {
    let steered = patrol_steer(&SteerInput {
        x_m: inp.x_m,
        y_m: inp.y_m,
        target_x_m: inp.target_x_m,
        target_y_m: inp.target_y_m,
        hold_rad: inp.hold_rad,
        heading_rad: inp.heading_rad,
    })?;
    let stepped = step_patrol_yaw(&YawStepInput {
        heading_rad: inp.heading_rad,
        error_rad: steered.error_rad,
        max_rate_rad_s: inp.max_rate_rad_s,
        dt_s: inp.dt_s,
    })?;
    Ok(TurnOutput {
        aim_rad: steered.aim_rad,
        error_rad: steered.error_rad,
        applied_rad: stepped.applied_rad,
        heading_rad: stepped.heading_rad,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample(rate: f64, heading: f64, target_x: f64, target_y: f64) -> TurnInput {
        TurnInput {
            x_m: 0.0,
            y_m: 0.0,
            target_x_m: target_x,
            target_y_m: target_y,
            hold_rad: 0.0,
            heading_rad: heading,
            max_rate_rad_s: rate,
            dt_s: 1.0,
        }
    }

    #[test]
    fn small_error_is_applied_in_full() {
        let out = patrol_turn(&sample(1.0, 0.2, 10.0, 0.0)).unwrap();
        assert!((out.aim_rad - 0.0).abs() < 1e-12);
        assert!((out.error_rad - -0.2).abs() < 1e-12);
        assert!((out.applied_rad - -0.2).abs() < 1e-12);
        assert!((out.heading_rad - 0.0).abs() < 1e-12);
    }

    #[test]
    fn large_error_is_clamped_to_the_rate() {
        let mut inp = sample(0.4, 0.0, 0.0, 10.0);
        inp.dt_s = 0.5;
        let out = patrol_turn(&inp).unwrap();
        assert!((out.aim_rad - std::f64::consts::FRAC_PI_2).abs() < 1e-12);
        assert!((out.error_rad - std::f64::consts::FRAC_PI_2).abs() < 1e-12);
        assert!((out.applied_rad - 0.2).abs() < 1e-12);
        assert!((out.heading_rad - 0.2).abs() < 1e-12);
    }

    #[test]
    fn a_zero_rate_is_rejected() {
        let err = patrol_turn(&sample(0.0, 0.0, 10.0, 0.0)).unwrap_err();
        assert_eq!(err, "max_rate_rad_s must be finite and > 0");
    }
}
