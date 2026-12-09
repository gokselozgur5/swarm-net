//! 3D multi-hop relay chain placement along a link corridor.

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Point3D {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RelayConfig {
    pub max_hop_distance_m: f64,
    pub min_altitude_m: f64,
    pub max_relays: usize,
}

#[derive(Debug, Clone, PartialEq)]
pub struct RelayPlan {
    pub relays: Vec<Point3D>,
    pub hop_count: usize,
    pub hop_distance_m: f64,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum RelayError {
    InvalidInput(&'static str),
    ExceedsMaxRelays { needed: usize, max_relays: usize },
}

fn is_finite_point(p: Point3D) -> bool {
    p.x.is_finite() && p.y.is_finite() && p.z.is_finite()
}

pub fn validate_inputs(src: Point3D, dst: Point3D, cfg: &RelayConfig) -> Result<(), RelayError> {
    if !is_finite_point(src) || !is_finite_point(dst) {
        return Err(RelayError::InvalidInput("endpoints must be finite"));
    }
    if !cfg.max_hop_distance_m.is_finite() || cfg.max_hop_distance_m <= 0.0 {
        return Err(RelayError::InvalidInput("max_hop_distance_m must be > 0"));
    }
    if !cfg.min_altitude_m.is_finite() || cfg.min_altitude_m < 0.0 {
        return Err(RelayError::InvalidInput("min_altitude_m must be >= 0"));
    }
    Ok(())
}
