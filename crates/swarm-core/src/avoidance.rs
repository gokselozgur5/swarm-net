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

/// Computes the 3D repulsion vector pushing `agent` away from `neighbor`.
pub fn pairwise_repulsion(agent: Vec3, neighbor: Vec3, config: AvoidanceConfig) -> Vec3 {
    let diff = agent.sub(neighbor);
    let dist = diff.norm();
    if dist <= 1e-6 || dist >= config.separation_radius {
        return Vec3::new(0.0, 0.0, 0.0);
    }
    let strength = config.repulsion_gain * (config.separation_radius - dist) / dist;
    diff.scale(strength)
}

/// Computes the clamped 3D separation vector for `agent` across all `neighbors`.
pub fn separation_vector(agent: Vec3, neighbors: &[Vec3], config: AvoidanceConfig) -> Vec3 {
    let mut total = Vec3::new(0.0, 0.0, 0.0);
    for &neighbor in neighbors {
        total = total.add(pairwise_repulsion(agent, neighbor, config));
    }
    let mag = total.norm();
    if mag > config.max_force && mag > 1e-6 {
        return total.scale(config.max_force / mag);
    }
    total
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_pairwise_repulsion_pushes_away() {
        let cfg = AvoidanceConfig {
            separation_radius: 10.0,
            repulsion_gain: 1.0,
            max_force: 20.0,
        };
        let agent = Vec3::new(0.0, 0.0, 0.0);
        let neighbor = Vec3::new(4.0, 0.0, 0.0);
        let rep = pairwise_repulsion(agent, neighbor, cfg);
        assert!(rep.x < 0.0);
        assert!((rep.x + 6.0).abs() < 1e-9);
        assert!(rep.y.abs() < 1e-9 && rep.z.abs() < 1e-9);
    }

    #[test]
    fn test_pairwise_repulsion_zero_and_outside_radius() {
        let cfg = AvoidanceConfig::default();
        let a = Vec3::new(1.0, 2.0, 3.0);
        assert_eq!(pairwise_repulsion(a, a, cfg), Vec3::new(0.0, 0.0, 0.0));
        let far = Vec3::new(100.0, 2.0, 3.0);
        assert_eq!(pairwise_repulsion(a, far, cfg), Vec3::new(0.0, 0.0, 0.0));
    }

    #[test]
    fn test_separation_vector_clamps_to_max_force() {
        let cfg = AvoidanceConfig {
            separation_radius: 20.0,
            repulsion_gain: 5.0,
            max_force: 4.0,
        };
        let agent = Vec3::new(0.0, 0.0, 0.0);
        let neighbors = [Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.0, 1.0, 0.0)];
        let sep = separation_vector(agent, &neighbors, cfg);
        let mag = sep.norm();
        assert!((mag - 4.0).abs() < 1e-9);
        assert!(sep.x < 0.0 && sep.y < 0.0);
    }

    #[test]
    fn test_separation_vector_symmetric_cancellation() {
        let cfg = AvoidanceConfig::default();
        let agent = Vec3::new(0.0, 0.0, 0.0);
        let neighbors = [Vec3::new(5.0, 0.0, 0.0), Vec3::new(-5.0, 0.0, 0.0)];
        let sep = separation_vector(agent, &neighbors, cfg);
        assert!(sep.norm() < 1e-6);
    }
}
