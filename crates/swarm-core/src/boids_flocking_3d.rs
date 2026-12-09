//! 3D Reynolds boids flocking controller.

/// 3D position and velocity state for a single boid.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BoidState3d {
    pub pos: [f64; 3],
    pub vel: [f64; 3],
}

impl BoidState3d {
    /// Returns true if all position and velocity components are finite.
    pub fn is_valid(&self) -> bool {
        self.pos.iter().all(|v| v.is_finite()) && self.vel.iter().all(|v| v.is_finite())
    }
}

/// Configuration for 3D Reynolds boids flocking.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BoidsConfig3d {
    pub neighbor_radius: f64,
    pub separation_radius: f64,
    pub sep_weight: f64,
    pub ali_weight: f64,
    pub coh_weight: f64,
    pub max_speed: f64,
}

impl BoidsConfig3d {
    /// Validates radii, weights, and speed limit against NaN, inf, and negative bounds.
    pub fn is_valid(&self) -> bool {
        self.neighbor_radius.is_finite()
            && self.neighbor_radius > 0.0
            && self.separation_radius.is_finite()
            && self.separation_radius > 0.0
            && self.max_speed.is_finite()
            && self.max_speed > 0.0
            && [self.sep_weight, self.ali_weight, self.coh_weight]
                .iter()
                .all(|w| w.is_finite() && *w >= 0.0)
    }
}
