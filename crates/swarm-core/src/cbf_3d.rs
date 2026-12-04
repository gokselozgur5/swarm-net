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

/// Project nominal velocity `u_nom` onto the safe half-spaces of all obstacles.
pub fn filter_velocity(
    pos: Vec3,
    u_nom: Vec3,
    obstacles: &[Vec3],
    cfg: &CbfConfig,
) -> Result<Vec3, CbfError> {
    if cfg.safety_radius <= 0.0 || cfg.alpha <= 0.0 || cfg.max_speed <= 0.0 {
        return Err(CbfError::InvalidConfig("parameters must be positive"));
    }
    let mut u = u_nom;
    for &obs in obstacles {
        let diff = pos - obs;
        let dist_sq = diff.norm_sq();
        if dist_sq < 1e-12 {
            continue;
        }
        let h = dist_sq - cfg.safety_radius * cfg.safety_radius;
        let grad_dot_u = 2.0 * diff.dot(u);
        let rhs = -cfg.alpha * h;
        if grad_dot_u < rhs {
            let step = (rhs - grad_dot_u) / (4.0 * dist_sq);
            u = u + diff * (2.0 * step);
        }
    }
    Ok(u.clamp_magnitude(cfg.max_speed))
}
