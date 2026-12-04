//! 3D pairwise separation and repulsion avoidance primitives.

use crate::vec3::Vec3;

/// Configuration parameters for pairwise separation/repulsion avoidance.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AvoidanceConfig {
    /// Minimum separation radius in meters.
    pub separation_radius: f64,
    /// Repulsion gain scalar.
    pub repulsion_gain: f64,
    /// Maximum magnitude of the resulting avoidance vector.
    pub max_force: f64,
}

impl Default for AvoidanceConfig {
    fn default() -> Self {
        Self {
            separation_radius: 15.0,
            repulsion_gain: 1.0,
            max_force: 10.0,
        }
    }
}
