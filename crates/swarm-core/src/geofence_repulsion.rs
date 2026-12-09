//! Smooth potential-field repulsion near cylindrical and box geofence boundaries.

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RepulsionConfig {
    pub margin_m: f64,
    pub gain: f64,
    pub max_speed: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum GeofenceShape {
    Cylinder {
        cx: f64,
        cy: f64,
        radius_m: f64,
    },
    Box2D {
        min_x: f64,
        max_x: f64,
        min_y: f64,
        max_y: f64,
    },
}

pub fn is_valid_config(cfg: &RepulsionConfig) -> bool {
    cfg.margin_m.is_finite()
        && cfg.margin_m > 0.0
        && cfg.gain.is_finite()
        && cfg.gain >= 0.0
        && cfg.max_speed.is_finite()
        && cfg.max_speed >= 0.0
}

pub fn is_valid_pos(x: f64, y: f64) -> bool {
    x.is_finite() && y.is_finite()
}

fn clamp_vec(vx: f64, vy: f64, max_speed: f64) -> (f64, f64) {
    let speed = vx.hypot(vy);
    if speed > max_speed && speed > 0.0 {
        let scale = max_speed / speed;
        (vx * scale, vy * scale)
    } else {
        (vx, vy)
    }
}

fn axis_repulsion(val: f64, min_v: f64, max_v: f64, cfg: &RepulsionConfig) -> f64 {
    if min_v >= max_v || !min_v.is_finite() || !max_v.is_finite() {
        return 0.0;
    }
    let d_low = val - min_v;
    let d_high = max_v - val;
    let push_low = if d_low < cfg.margin_m {
        cfg.gain * (cfg.margin_m - d_low) / cfg.margin_m
    } else {
        0.0
    };
    let push_high = if d_high < cfg.margin_m {
        cfg.gain * (cfg.margin_m - d_high) / cfg.margin_m
    } else {
        0.0
    };
    push_low - push_high
}

pub fn compute_repulsion(
    x: f64,
    y: f64,
    shape: GeofenceShape,
    cfg: &RepulsionConfig,
) -> (f64, f64) {
    if !is_valid_pos(x, y) || !is_valid_config(cfg) {
        return (0.0, 0.0);
    }
    match shape {
        GeofenceShape::Cylinder { cx, cy, radius_m } => {
            if !cx.is_finite() || !cy.is_finite() || !radius_m.is_finite() || radius_m <= 0.0 {
                return (0.0, 0.0);
            }
            let dx = x - cx;
            let dy = y - cy;
            let r = dx.hypot(dy);
            let dist = radius_m - r;
            if dist >= cfg.margin_m || r == 0.0 {
                return (0.0, 0.0);
            }
            let mag = (cfg.gain * (cfg.margin_m - dist) / cfg.margin_m).min(cfg.max_speed);
            (-dx / r * mag, -dy / r * mag)
        }
        GeofenceShape::Box2D {
            min_x,
            max_x,
            min_y,
            max_y,
        } => {
            let vx = axis_repulsion(x, min_x, max_x, cfg);
            let vy = axis_repulsion(y, min_y, max_y, cfg);
            clamp_vec(vx, vy, cfg.max_speed)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cfg() -> RepulsionConfig {
        RepulsionConfig {
            margin_m: 10.0,
            gain: 4.0,
            max_speed: 3.0,
        }
    }

    #[test]
    fn cylinder_interior_zero_and_boundary_inward() {
        let fence = GeofenceShape::Cylinder {
            cx: 0.0,
            cy: 0.0,
            radius_m: 50.0,
        };
        assert_eq!(compute_repulsion(10.0, 0.0, fence, &cfg()), (0.0, 0.0));
        let (vx, vy) = compute_repulsion(45.0, 0.0, fence, &cfg());
        assert!((vx + 2.0).abs() < 1e-9 && vy.abs() < 1e-9);
    }

    #[test]
    fn box_boundary_and_clamp() {
        let fence = GeofenceShape::Box2D {
            min_x: 0.0,
            max_x: 100.0,
            min_y: 0.0,
            max_y: 100.0,
        };
        assert_eq!(compute_repulsion(50.0, 50.0, fence, &cfg()), (0.0, 0.0));
        let (vx, vy) = compute_repulsion(95.0, 95.0, fence, &cfg());
        assert!(vx < 0.0 && vy < 0.0);
        assert!((vx.hypot(vy) - 3.0).abs() < 1e-9 || vx.hypot(vy) <= 3.0 + 1e-9);
    }

    #[test]
    fn non_finite_and_zero_margin_guards() {
        let fence = GeofenceShape::Cylinder {
            cx: 0.0,
            cy: 0.0,
            radius_m: 50.0,
        };
        assert_eq!(compute_repulsion(f64::NAN, 0.0, fence, &cfg()), (0.0, 0.0));
        let bad_cfg = RepulsionConfig {
            margin_m: 0.0,
            gain: 4.0,
            max_speed: 3.0,
        };
        assert_eq!(compute_repulsion(45.0, 0.0, fence, &bad_cfg), (0.0, 0.0));
    }
}
