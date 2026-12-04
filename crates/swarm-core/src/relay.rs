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
