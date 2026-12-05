//! Deterministic RANSAC ground plane fitting and landing slope safety estimator.
use crate::vec3::Vec3;

/// Errors returned by LiDAR ground plane fitting and landing validation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GroundPlaneError {
    InsufficientPoints,
    NonFinitePoint,
    InvalidConfig(&'static str),
    DegenerateCloud,
}

/// Fitted 3D ground plane `normal . p + d = 0` with upward `+Z` orientation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PlaneModel {
    pub normal: Vec3,
    pub d: f64,
    pub tilt_rad: f64,
    pub tilt_deg: f64,
}

impl PlaneModel {
    /// Returns signed orthogonal distance from `point` to the plane in meters.
    pub fn signed_distance(&self, point: Vec3) -> f64 {
        self.normal.dot(point) + self.d
    }

    /// Returns absolute orthogonal distance from `point` to the plane in meters.
    pub fn abs_distance(&self, point: Vec3) -> f64 {
        self.signed_distance(point).abs()
    }

    /// Evaluates plane elevation `z` at `(x, y)` if the normal is non-horizontal.
    pub fn height_at(&self, x: f64, y: f64) -> Option<f64> {
        (self.normal.z > 1e-9).then(|| -(self.normal.x * x + self.normal.y * y + self.d) / self.normal.z)
    }
}
