use crate::vec3::Vec3;

/// Spherical RF jamming zone with packet-loss probability.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct JamZone {
    pub center: Vec3,
    pub radius: f64,
    pub loss_prob: f64,
}

impl JamZone {
    /// Create a new jamming zone with clamped loss probability [0.0, 1.0].
    pub fn new(center: Vec3, radius: f64, loss_prob: f64) -> Self {
        Self {
            center,
            radius: radius.max(0.0),
            loss_prob: loss_prob.clamp(0.0, 1.0),
        }
    }

    /// Return true when `pos` lies inside or on the zone boundary.
    pub fn contains(&self, pos: Vec3) -> bool {
        self.center.sub(pos).norm_sq() <= self.radius * self.radius
    }
}
