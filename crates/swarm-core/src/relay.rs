//! Communication relay node placement and hop-chain evaluation.

use crate::vec3::Vec3;

/// Errors returned by relay planning and selection operations.
#[derive(Debug, Clone, PartialEq)]
pub enum RelayError {
    InvalidRange,
    EmptyCandidates,
    UnreachableTarget,
}

/// Configuration for relay placement and link-budget thresholds.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RelayConfig {
    pub max_hop_range_m: f64,
    pub min_margin_db: f64,
    pub path_loss_exp: f64,
}

impl Default for RelayConfig {
    fn default() -> Self {
        Self {
            max_hop_range_m: 500.0,
            min_margin_db: 10.0,
            path_loss_exp: 2.2,
        }
    }
}

/// A candidate or placed relay node in 3D space.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RelayNode {
    pub id: u32,
    pub position: Vec3,
    pub battery_pct: f64,
}

fn distance_m(a: Vec3, b: Vec3) -> f64 {
    let dx = b.x - a.x;
    let dy = b.y - a.y;
    let dz = b.z - a.z;
    (dx * dx + dy * dy + dz * dz).sqrt()
}

/// Computes evenly spaced relay positions between `origin` and `target`.
pub fn plan_relay_positions(
    origin: Vec3,
    target: Vec3,
    config: &RelayConfig,
) -> Result<Vec<Vec3>, RelayError> {
    if config.max_hop_range_m <= 0.0 {
        return Err(RelayError::InvalidRange);
    }
    let dist = distance_m(origin, target);
    if dist <= config.max_hop_range_m {
        return Ok(Vec::new());
    }
    let hops = (dist / config.max_hop_range_m).ceil() as usize;
    let mut positions = Vec::with_capacity(hops - 1);
    for i in 1..hops {
        let t = (i as f64) / (hops as f64);
        positions.push(Vec3::new(
            origin.x + (target.x - origin.x) * t,
            origin.y + (target.y - origin.y) * t,
            origin.z + (target.z - origin.z) * t,
        ));
    }
    Ok(positions)
}
