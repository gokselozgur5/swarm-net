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

/// Deterministic RANSAC parameters for 3-point ground plane estimation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RansacConfig {
    pub max_iterations: usize,
    pub inlier_threshold_m: f64,
    pub seed: u64,
    pub min_cross_norm: f64,
}

impl Default for RansacConfig {
    fn default() -> Self {
        Self { max_iterations: 64, inlier_threshold_m: 0.08, seed: 0x9E37_79B9_7F4A_7C15, min_cross_norm: 1e-4 }
    }
}

impl RansacConfig {
    /// Validates finite positive threshold, non-zero iteration budget, and area guard.
    pub fn validate(&self) -> Result<(), GroundPlaneError> {
        if self.max_iterations == 0 {
            return Err(GroundPlaneError::InvalidConfig("max_iterations must be positive"));
        }
        if !self.inlier_threshold_m.is_finite() || self.inlier_threshold_m <= 0.0 {
            return Err(GroundPlaneError::InvalidConfig("inlier_threshold_m must be positive"));
        }
        if !self.min_cross_norm.is_finite() || self.min_cross_norm <= 0.0 {
            return Err(GroundPlaneError::InvalidConfig("min_cross_norm must be positive"));
        }
        Ok(())
    }
}
