//! Operator picture: range, closing speed, capture, and eta from the current pose.

use crate::patrol_capture::{evaluate_capture, CaptureInput, CapturePose};
use crate::patrol_closure::{evaluate_closure, ClosureInput, ClosurePose};
use crate::patrol_time_to_go::{patrol_time_to_go, TimeToGoInput};

/// Current pose, target, velocity, and the capture radius.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PictureInput {
    pub x_m: f64,
    pub y_m: f64,
    pub target_x_m: f64,
    pub target_y_m: f64,
    pub vx_mps: f64,
    pub vy_mps: f64,
    pub radius_m: f64,
}

/// What the operator sees without moving the vehicle.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PictureOutput {
    pub distance_m: f64,
    pub closure_mps: f64,
    pub captured: bool,
    pub eta_s: f64,
}

/// Reads range, closure, capture, and eta. The pose stays where it is.
pub fn patrol_picture(inp: &PictureInput) -> Result<PictureOutput, &'static str> {
    let here = evaluate_capture(&CaptureInput {
        pose: CapturePose {
            x_m: inp.x_m,
            y_m: inp.y_m,
        },
        target: CapturePose {
            x_m: inp.target_x_m,
            y_m: inp.target_y_m,
        },
        radius_m: inp.radius_m,
    })?;
    let closing = evaluate_closure(&ClosureInput {
        pose: ClosurePose {
            x_m: inp.x_m,
            y_m: inp.y_m,
        },
        target: ClosurePose {
            x_m: inp.target_x_m,
            y_m: inp.target_y_m,
        },
        vx_mps: inp.vx_mps,
        vy_mps: inp.vy_mps,
    })?;
    let eta_s = if here.captured {
        0.0
    } else {
        let speed_mps = inp.vx_mps.hypot(inp.vy_mps);
        patrol_time_to_go(&TimeToGoInput {
            remaining_m: here.distance_m,
            speed_mps,
        })?
    };
    Ok(PictureOutput {
        distance_m: here.distance_m,
        closure_mps: closing.closure_mps,
        captured: here.captured,
        eta_s,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn pic(tx: f64, vx: f64, vy: f64, radius: f64) -> PictureInput {
        PictureInput {
            x_m: 0.0,
            y_m: 0.0,
            target_x_m: tx,
            target_y_m: 0.0,
            vx_mps: vx,
            vy_mps: vy,
            radius_m: radius,
        }
    }

    #[test]
    fn reports_closure_and_eta_from_here() {
        let out = patrol_picture(&pic(10.0, 4.0, 0.0, 1.0)).unwrap();
        assert!((out.distance_m - 10.0).abs() < 1e-12);
        assert!((out.closure_mps - 4.0).abs() < 1e-12);
        assert!(!out.captured);
        assert!((out.eta_s - 2.5).abs() < 1e-12);
    }

    #[test]
    fn inside_the_radius_has_zero_eta_while_stopped() {
        let out = patrol_picture(&pic(3.0, 0.0, 0.0, 4.0)).unwrap();
        assert!(out.captured);
        assert_eq!(out.eta_s, 0.0);
        assert!((out.distance_m - 3.0).abs() < 1e-12);
    }

    #[test]
    fn stopped_outside_is_an_error() {
        let err = patrol_picture(&pic(10.0, 0.0, 0.0, 1.0));
        assert_eq!(err, Err("speed_mps must be > 0 when remaining_m > 0"));
    }
}
