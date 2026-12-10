//! A new order starts from the pose the current order just reached.

use crate::patrol_dash::{patrol_dash, DashInput};

/// Current pose and target, the replacement target, and one tick for each.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct OrderInput {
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

/// Pose and heading after the new order's first tick.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct OrderOutput {
    pub x_m: f64,
    pub y_m: f64,
    pub heading_rad: f64,
    pub applied_rad: f64,
    pub speed_mps: f64,
    pub remaining_m: f64,
    pub captured: bool,
    pub eta_s: f64,
}

/// Walks the current target one tick, then the new target from that pose.
pub fn patrol_order(inp: &OrderInput) -> Result<OrderOutput, String> {
    let first = patrol_dash(&DashInput {
        x_m: inp.x_m,
        y_m: inp.y_m,
        target_x_m: inp.target_x_m,
        target_y_m: inp.target_y_m,
        hold_rad: inp.hold_rad,
        heading_rad: inp.heading_rad,
        max_speed_mps: inp.max_speed_mps,
        max_rate_rad_s: inp.max_rate_rad_s,
        dt_s: inp.dt_s,
        radius_m: inp.radius_m,
    })?;
    let second = patrol_dash(&DashInput {
        x_m: first.x_m,
        y_m: first.y_m,
        target_x_m: inp.next_x_m,
        target_y_m: inp.next_y_m,
        hold_rad: inp.hold_rad,
        heading_rad: first.heading_rad,
        max_speed_mps: inp.max_speed_mps,
        max_rate_rad_s: inp.max_rate_rad_s,
        dt_s: inp.next_dt_s,
        radius_m: inp.radius_m,
    })?;
    Ok(OrderOutput {
        x_m: second.x_m,
        y_m: second.y_m,
        heading_rad: second.heading_rad,
        applied_rad: second.applied_rad,
        speed_mps: second.speed_mps,
        remaining_m: second.remaining_m,
        captured: second.captured,
        eta_s: second.eta_s,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample(next_x: f64, next_y: f64, next_dt: f64) -> OrderInput {
        OrderInput {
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
            next_dt_s: next_dt,
            radius_m: 1.0,
        }
    }

    #[test]
    fn the_new_order_starts_where_the_first_tick_landed() {
        let out = patrol_order(&sample(8.0, 10.0, 1.0)).unwrap();
        assert!((out.x_m - 8.0).abs() < 1e-12);
        assert!((out.y_m - 4.0).abs() < 1e-12);
        assert!((out.speed_mps - 4.0).abs() < 1e-12);
        assert!((out.remaining_m - 6.0).abs() < 1e-12);
        assert!((out.heading_rad - 1.0).abs() < 1e-12);
        assert!((out.applied_rad - 1.0).abs() < 1e-12);
        assert!(!out.captured);
    }

    #[test]
    fn a_new_order_on_the_landing_does_not_return_to_the_origin() {
        let out = patrol_order(&sample(8.0, 0.0, 1.0)).unwrap();
        assert!((out.x_m - 8.0).abs() < 1e-12);
        assert!((out.y_m - 0.0).abs() < 1e-12);
        assert!((out.speed_mps - 0.0).abs() < 1e-12);
        assert!(out.captured);
    }

    #[test]
    fn a_zero_rate_is_rejected() {
        let mut inp = sample(8.0, 10.0, 1.0);
        inp.max_rate_rad_s = 0.0;
        assert!(patrol_order(&inp).is_err());
    }
}
