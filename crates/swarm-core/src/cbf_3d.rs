//! 3D Control Barrier Function (CBF) safety filter for collision avoidance.

use crate::vec3::Vec3;

/// Configuration for the 3D CBF safety filter.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CbfConfig {
    /// Minimum safe separation radius (meters).
    pub safety_radius: f64,
    /// Class-K decay gain alpha (> 0).
    pub alpha: f64,
    /// Maximum allowed output speed (m/s).
    pub max_speed: f64,
}

impl Default for CbfConfig {
    fn default() -> Self {
        Self {
            safety_radius: 2.0,
            alpha: 1.5,
            max_speed: 15.0,
        }
    }
}

/// Errors returned by CBF validation or filtering.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum CbfError {
    InvalidConfig(&'static str),
}

/// Evaluate barrier function h(p, obs) = ||p - obs||^2 - R^2.
pub fn barrier_value(pos: Vec3, obstacle: Vec3, safety_radius: f64) -> f64 {
    let diff = pos - obstacle;
    diff.norm_sq() - safety_radius * safety_radius
}
