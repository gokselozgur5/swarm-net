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
    let diff = pos.sub(obstacle);
    diff.dot(diff) - safety_radius * safety_radius
}

const MAX_PROJECTION_ITERS: usize = 256;
const CONSTRAINT_TOL: f64 = 1e-9;

/// Project nominal velocity `u_nom` onto the safe half-spaces of all obstacles.
pub fn filter_velocity(
    pos: Vec3,
    u_nom: Vec3,
    obstacles: &[Vec3],
    cfg: &CbfConfig,
) -> Result<Vec3, CbfError> {
    if !cfg.safety_radius.is_finite()
        || !cfg.alpha.is_finite()
        || !cfg.max_speed.is_finite()
        || cfg.safety_radius <= 0.0
        || cfg.alpha <= 0.0
        || cfg.max_speed <= 0.0
    {
        return Err(CbfError::InvalidConfig(
            "parameters must be finite and positive",
        ));
    }
    if !pos.x.is_finite()
        || !pos.y.is_finite()
        || !pos.z.is_finite()
        || !u_nom.x.is_finite()
        || !u_nom.y.is_finite()
        || !u_nom.z.is_finite()
        || obstacles
            .iter()
            .any(|o| !o.x.is_finite() || !o.y.is_finite() || !o.z.is_finite())
    {
        return Err(CbfError::InvalidConfig("inputs must be finite"));
    }
    let mut u = u_nom;
    for _ in 0..MAX_PROJECTION_ITERS {
        let mut violated = false;
        for &obs in obstacles {
            let diff = pos.sub(obs);
            let dist_sq = diff.dot(diff);
            if dist_sq < 1e-12 {
                continue;
            }
            let h = dist_sq - cfg.safety_radius * cfg.safety_radius;
            let grad_dot_u = 2.0 * diff.dot(u);
            let rhs = -cfg.alpha * h;
            if grad_dot_u + CONSTRAINT_TOL < rhs {
                let step = (rhs - grad_dot_u) / (4.0 * dist_sq);
                u = u.add(diff.scale(2.0 * step));
                violated = true;
            }
        }
        let clamped = u.clamp_norm(cfg.max_speed);
        if clamped.sub(u).norm() > CONSTRAINT_TOL {
            u = clamped;
            violated = true;
        }
        if !violated {
            break;
        }
    }
    Ok(u.clamp_norm(cfg.max_speed))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn preserves_safe_nominal_velocity() {
        let cfg = CbfConfig::default();
        let pos = Vec3::new(10.0, 0.0, 0.0);
        let u_nom = Vec3::new(1.0, 0.0, 0.0);
        let u = filter_velocity(pos, u_nom, &[Vec3::default()], &cfg).unwrap();
        assert!(u.sub(u_nom).norm() < 1e-9);
    }

    #[test]
    fn deflects_head_on_collision_velocity() {
        let cfg = CbfConfig::default();
        let pos = Vec3::new(2.1, 0.0, 0.0);
        let u_nom = Vec3::new(-5.0, 0.0, 0.0);
        let u = filter_velocity(pos, u_nom, &[Vec3::default()], &cfg).unwrap();
        assert!(u.x > u_nom.x);
    }

    #[test]
    fn rejects_invalid_config() {
        let cfg = CbfConfig {
            safety_radius: 0.0,
            ..Default::default()
        };
        assert!(matches!(
            filter_velocity(Vec3::default(), Vec3::default(), &[], &cfg),
            Err(CbfError::InvalidConfig(_))
        ));
    }

    #[test]
    fn multi_obstacle_output_satisfies_every_barrier() {
        let cfg = CbfConfig::default();
        let pos = Vec3::new(0.0, 0.0, 50.0);
        let obstacles = [
            Vec3::new(1.798, 2.543, 50.454),
            Vec3::new(2.532, -2.240, 49.588),
            Vec3::new(5.200, 0.008, 48.416),
        ];
        let u_nom = Vec3::new(6.585, 0.342, 0.0);
        let u = filter_velocity(pos, u_nom, &obstacles, &cfg).unwrap();
        for (idx, &obs) in obstacles.iter().enumerate() {
            let diff = pos.sub(obs);
            let h = barrier_value(pos, obs, cfg.safety_radius);
            let margin = 2.0 * diff.dot(u) + cfg.alpha * h;
            assert!(
                margin >= -1e-6,
                "obstacle {idx} barrier violated: margin={margin}"
            );
        }
    }

    #[test]
    fn rejects_non_finite_config() {
        for cfg in [
            CbfConfig {
                safety_radius: f64::NAN,
                ..Default::default()
            },
            CbfConfig {
                alpha: f64::INFINITY,
                ..Default::default()
            },
            CbfConfig {
                max_speed: f64::NAN,
                ..Default::default()
            },
        ] {
            assert!(matches!(
                filter_velocity(Vec3::default(), Vec3::default(), &[], &cfg),
                Err(CbfError::InvalidConfig(_))
            ));
        }
        let nan_vel = Vec3::new(f64::NAN, 0.0, 0.0);
        assert!(matches!(
            filter_velocity(Vec3::default(), nan_vel, &[], &CbfConfig::default()),
            Err(CbfError::InvalidConfig(_))
        ));
    }

    #[test]
    fn clamped_output_preserves_barrier_when_feasible() {
        let cfg = CbfConfig {
            safety_radius: 2.0,
            alpha: 1.0,
            max_speed: 2.0,
        };
        let pos = Vec3::new(1.5, 0.0, 0.0);
        let obs = Vec3::default();
        let u_nom = Vec3::new(0.0, 10.0, 0.0);
        let u = filter_velocity(pos, u_nom, &[obs], &cfg).unwrap();
        let diff = pos.sub(obs);
        let h = barrier_value(pos, obs, cfg.safety_radius);
        let margin = 2.0 * diff.dot(u) + cfg.alpha * h;
        assert!(
            margin >= -1e-6,
            "barrier violated after clamping: margin={margin}, u={u:?}"
        );
    }
}
