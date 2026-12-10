//! One patrol tick: advance from the current pose, then report time to go.

use crate::patrol_time_to_go::{patrol_time_to_go, TimeToGoInput};
use crate::patrol_track_step::{step_patrol_track, TrackPose, TrackStepInput};

/// Current pose, aim point, speed, and time step for one composed patrol tick.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LegTickInput {
    pub pose: TrackPose,
    pub target: TrackPose,
    pub speed_mps: f64,
    pub dt_s: f64,
}

/// Pose after the step, distance left, arrival flag, and seconds remaining.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LegTickOutput {
    pub pose: TrackPose,
    pub remaining_m: f64,
    pub reached: bool,
    pub eta_s: f64,
}

/// Advances the pose, then converts the distance still left into seconds.
pub fn tick_patrol_leg(inp: &LegTickInput) -> Result<LegTickOutput, &'static str> {
    let stepped = step_patrol_track(&TrackStepInput {
        pose: inp.pose,
        target: inp.target,
        speed_mps: inp.speed_mps,
        dt_s: inp.dt_s,
    })?;
    let eta_s = patrol_time_to_go(&TimeToGoInput {
        remaining_m: stepped.remaining_m,
        speed_mps: inp.speed_mps,
    })?;
    Ok(LegTickOutput {
        pose: stepped.pose,
        remaining_m: stepped.remaining_m,
        reached: stepped.reached,
        eta_s,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tick(x: f64, y: f64, tx: f64, ty: f64, speed: f64, dt: f64) -> LegTickInput {
        LegTickInput {
            pose: TrackPose { x_m: x, y_m: y },
            target: TrackPose { x_m: tx, y_m: ty },
            speed_mps: speed,
            dt_s: dt,
        }
    }

    #[test]
    fn walks_and_reports_the_remaining_seconds() {
        let out = tick_patrol_leg(&tick(0.0, 0.0, 10.0, 0.0, 5.0, 1.0)).unwrap();
        assert!((out.pose.x_m - 5.0).abs() < 1e-12);
        assert!((out.remaining_m - 5.0).abs() < 1e-12);
        assert!(!out.reached);
        assert!((out.eta_s - 1.0).abs() < 1e-12);
    }

    #[test]
    fn arrival_reports_zero_seconds() {
        let out = tick_patrol_leg(&tick(8.0, 0.0, 10.0, 0.0, 5.0, 1.0)).unwrap();
        assert!((out.pose.x_m - 10.0).abs() < 1e-12);
        assert!(out.reached);
        assert_eq!(out.eta_s, 0.0);
    }

    #[test]
    fn stopped_short_of_the_target_is_an_error() {
        let err = tick_patrol_leg(&tick(1.0, -2.0, 1.0, 4.0, 0.0, 1.0));
        assert_eq!(err, Err("speed_mps must be > 0 when remaining_m > 0"));
    }
}
