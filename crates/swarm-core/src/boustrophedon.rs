//! Boustrophedon (lawnmower) 2D coverage path planner.

use std::fmt;

#[derive(Debug, Clone, PartialEq)]
pub enum BoustroError {
    InvalidDimensions,
    InvalidSwath,
}

impl fmt::Display for BoustroError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidDimensions => write!(f, "width and height must be positive"),
            Self::InvalidSwath => write!(f, "swath width must be positive"),
        }
    }
}

impl std::error::Error for BoustroError {}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Waypoint2D {
    pub x: f64,
    pub y: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BoustroConfig {
    pub origin: Waypoint2D,
    pub width: f64,
    pub height: f64,
    pub swath_width: f64,
    pub angle_rad: f64,
    pub overshoot: f64,
}

#[derive(Debug, Clone, PartialEq)]
pub struct BoustroPath {
    pub waypoints: Vec<Waypoint2D>,
    pub lane_count: usize,
    pub total_length: f64,
}

fn rotate_point(p: Waypoint2D, origin: Waypoint2D, cos_a: f64, sin_a: f64) -> Waypoint2D {
    Waypoint2D {
        x: origin.x + p.x * cos_a - p.y * sin_a,
        y: origin.y + p.x * sin_a + p.y * cos_a,
    }
}

const MAX_LANES: usize = 1_000_000;

pub fn generate_boustrophedon_path(cfg: &BoustroConfig) -> Result<BoustroPath, BoustroError> {
    let dims_valid = cfg.width.is_finite()
        && cfg.height.is_finite()
        && cfg.width > 0.0
        && cfg.height > 0.0
        && cfg.origin.x.is_finite()
        && cfg.origin.y.is_finite()
        && cfg.angle_rad.is_finite()
        && cfg.overshoot.is_finite();
    if !dims_valid {
        return Err(BoustroError::InvalidDimensions);
    }
    if !cfg.swath_width.is_finite() || cfg.swath_width <= 0.0 {
        return Err(BoustroError::InvalidSwath);
    }
    let lanes_f = (cfg.height / cfg.swath_width).ceil();
    if !lanes_f.is_finite() || lanes_f > MAX_LANES as f64 {
        return Err(BoustroError::InvalidSwath);
    }
    let lane_count = (lanes_f as usize).max(1);
    let capacity = lane_count
        .checked_mul(2)
        .ok_or(BoustroError::InvalidSwath)?;
    let (sin_a, cos_a) = cfg.angle_rad.sin_cos();
    let mut waypoints = Vec::with_capacity(capacity);
    for i in 0..lane_count {
        let y = ((i as f64 + 0.5) * cfg.swath_width).min(cfg.height);
        let (x0, x1) = if i % 2 == 0 {
            (-cfg.overshoot, cfg.width + cfg.overshoot)
        } else {
            (cfg.width + cfg.overshoot, -cfg.overshoot)
        };
        waypoints.push(rotate_point(
            Waypoint2D { x: x0, y },
            cfg.origin,
            cos_a,
            sin_a,
        ));
        waypoints.push(rotate_point(
            Waypoint2D { x: x1, y },
            cfg.origin,
            cos_a,
            sin_a,
        ));
    }
    let total_length = waypoints
        .windows(2)
        .map(|w| (w[1].x - w[0].x).hypot(w[1].y - w[0].y))
        .sum();
    Ok(BoustroPath {
        waypoints,
        lane_count,
        total_length,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn generates_alternating_lanes() {
        let cfg = BoustroConfig {
            origin: Waypoint2D { x: 0.0, y: 0.0 },
            width: 100.0,
            height: 20.0,
            swath_width: 10.0,
            angle_rad: 0.0,
            overshoot: 0.0,
        };
        let path = generate_boustrophedon_path(&cfg).expect("valid config");
        assert_eq!(path.lane_count, 2);
        assert_eq!(path.waypoints.len(), 4);
        assert!((path.waypoints[0].x - 0.0).abs() < 1e-9);
        assert!((path.waypoints[1].x - 100.0).abs() < 1e-9);
        assert!((path.waypoints[2].x - 100.0).abs() < 1e-9);
        assert!((path.waypoints[3].x - 0.0).abs() < 1e-9);
        assert!((path.total_length - 210.0).abs() < 1e-9);
    }

    #[test]
    fn rejects_invalid_inputs() {
        let bad_dim = BoustroConfig {
            origin: Waypoint2D { x: 0.0, y: 0.0 },
            width: 0.0,
            height: 10.0,
            swath_width: 5.0,
            angle_rad: 0.0,
            overshoot: 0.0,
        };
        assert_eq!(
            generate_boustrophedon_path(&bad_dim),
            Err(BoustroError::InvalidDimensions)
        );
        let bad_swath = BoustroConfig {
            width: 10.0,
            swath_width: -1.0,
            ..bad_dim
        };
        assert_eq!(
            generate_boustrophedon_path(&bad_swath),
            Err(BoustroError::InvalidSwath)
        );
    }

    #[test]
    fn rejects_non_finite_and_excessive_lane_inputs() {
        let base = BoustroConfig {
            origin: Waypoint2D { x: 0.0, y: 0.0 },
            width: 100.0,
            height: 50.0,
            swath_width: 10.0,
            angle_rad: 0.0,
            overshoot: 0.0,
        };
        let dim_cases: &[fn(&mut BoustroConfig)] = &[
            |c| c.width = f64::NAN,
            |c| c.width = f64::INFINITY,
            |c| c.height = f64::NAN,
            |c| c.height = f64::INFINITY,
            |c| c.origin.x = f64::NAN,
            |c| c.origin.y = f64::INFINITY,
            |c| c.angle_rad = f64::NAN,
            |c| c.overshoot = f64::NAN,
        ];
        for mutate in dim_cases {
            let mut cfg = base;
            mutate(&mut cfg);
            assert_eq!(
                generate_boustrophedon_path(&cfg),
                Err(BoustroError::InvalidDimensions)
            );
        }
        for swath in [f64::NAN, f64::INFINITY, 1e-300] {
            let mut cfg = base;
            cfg.swath_width = swath;
            assert_eq!(
                generate_boustrophedon_path(&cfg),
                Err(BoustroError::InvalidSwath)
            );
        }
    }
}
