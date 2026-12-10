//! Closing speed toward the order that replaced the current one.

use crate::patrol_closure::{evaluate_closure, ClosureInput, ClosurePose};
use crate::patrol_order::{patrol_order, OrderInput};

/// Current pose and target, the replacement target, and one tick for each.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FollowInput {
    pub x_m: f64,
    pub y_m: f64,
    pub target_x_m: f64,
    pub target_y_m: f64,
    pub next_x_m: f64,
    pub next_y_m: f64,
    pub hold_rad: f64,
    pub heading_rad: f64,
    pub max_speed_mps: f64,
    pub max_rate_rad_s: f64,
    pub dt_s: f64,
    pub next_dt_s: f64,
    pub radius_m: f64,
}

/// The new order's first tick, plus the closing speed toward that order.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FollowOutput {
    pub x_m: f64,
    pub y_m: f64,
    pub heading_rad: f64,
    pub speed_mps: f64,
    pub remaining_m: f64,
    pub captured: bool,
    pub eta_s: f64,
    pub closure_mps: f64,
}

/// Walks the new order, then reads the closing speed from the pose it reached.
pub fn patrol_follow(inp: &FollowInput) -> Result<FollowOutput, String> {
    let ordered = patrol_order(&OrderInput {
        x_m: inp.x_m,
        y_m: inp.y_m,
        target_x_m: inp.target_x_m,
        target_y_m: inp.target_y_m,
        next_x_m: inp.next_x_m,
        next_y_m: inp.next_y_m,
        hold_rad: inp.hold_rad,
        heading_rad: inp.heading_rad,
        max_speed_mps: inp.max_speed_mps,
        max_rate_rad_s: inp.max_rate_rad_s,
        dt_s: inp.dt_s,
        next_dt_s: inp.next_dt_s,
        radius_m: inp.radius_m,
    })?;
    let (vx_mps, vy_mps) = if ordered.remaining_m == 0.0 || ordered.speed_mps == 0.0 {
        (0.0, 0.0)
    } else {
        let scale = ordered.speed_mps / ordered.remaining_m;
        (
            (inp.next_x_m - ordered.x_m) * scale,
            (inp.next_y_m - ordered.y_m) * scale,
        )
    };
    let closing = evaluate_closure(&ClosureInput {
        pose: ClosurePose {
            x_m: ordered.x_m,
            y_m: ordered.y_m,
        },
        target: ClosurePose {
            x_m: inp.next_x_m,
            y_m: inp.next_y_m,
        },
        vx_mps,
        vy_mps,
    })
    .map_err(str::to_string)?;
    Ok(FollowOutput {
        x_m: ordered.x_m,
        y_m: ordered.y_m,
        heading_rad: ordered.heading_rad,
        speed_mps: ordered.speed_mps,
        remaining_m: ordered.remaining_m,
        captured: ordered.captured,
        eta_s: ordered.eta_s,
        closure_mps: closing.closure_mps,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample(next_x: f64, next_y: f64) -> FollowInput {
        FollowInput {
            x_m: 0.0,
            y_m: 0.0,
            target_x_m: 10.0,
            target_y_m: 0.0,
            next_x_m: next_x,
            next_y_m: next_y,
            hold_rad: 0.0,
            heading_rad: 0.2,
            max_speed_mps: 4.0,
            max_rate_rad_s: 1.0,
            dt_s: 2.0,
            next_dt_s: 1.0,
            radius_m: 1.0,
        }
    }

    #[test]
    fn closure_matches_the_speed_toward_the_new_order() {
        let out = patrol_follow(&sample(8.0, 10.0)).unwrap();
        assert!((out.x_m - 8.0).abs() < 1e-12);
        assert!((out.y_m - 4.0).abs() < 1e-12);
        assert!((out.speed_mps - 4.0).abs() < 1e-12);
        assert!((out.remaining_m - 6.0).abs() < 1e-12);
        assert!((out.closure_mps - 4.0).abs() < 1e-12);
        assert!(!out.captured);
    }

    #[test]
    fn a_hold_on_the_landing_closes_at_zero() {
        let out = patrol_follow(&sample(8.0, 0.0)).unwrap();
        assert!((out.x_m - 8.0).abs() < 1e-12);
        assert!((out.speed_mps - 0.0).abs() < 1e-12);
        assert!(out.captured);
        assert!((out.closure_mps - 0.0).abs() < 1e-12);
    }

    #[test]
    fn arrival_on_the_new_order_closes_at_zero() {
        let out = patrol_follow(&sample(8.0, 3.0)).unwrap();
        assert!((out.x_m - 8.0).abs() < 1e-12);
        assert!((out.y_m - 3.0).abs() < 1e-12);
        assert!((out.remaining_m - 0.0).abs() < 1e-12);
        assert!(out.captured);
        assert!((out.closure_mps - 0.0).abs() < 1e-12);
    }
}
