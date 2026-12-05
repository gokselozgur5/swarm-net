//! Lost-in-space star triangle matcher and Wahba attitude estimator.

use crate::vec3::Vec3;
use std::f64::consts::PI;

/// Errors returned by star catalog construction and lost-in-space matching.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StarTrackerError {
    NonFiniteInput,
    DegenerateVector,
    EmptyCatalog,
    InsufficientStars,
    DuplicateCatalogId,
    DegenerateTriangle,
    InvalidConfig(&'static str),
    NoMatchFound,
}

/// Inertial-frame catalog star entry.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CatalogStar {
    pub id: u32,
    pub dir_inertial: Vec3,
    pub magnitude: f64,
}

/// Body-frame observed star centroid direction.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StarObservation {
    pub dir_body: Vec3,
    pub weight: f64,
}

/// Tuning parameters for lost-in-space triangle matching and verification.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StarTrackerConfig {
    pub angle_tol_rad: f64,
    pub min_separation_rad: f64,
    pub max_fov_rad: f64,
    pub residual_tol_rad: f64,
    pub min_matched_stars: usize,
}

impl Default for StarTrackerConfig {
    fn default() -> Self {
        Self {
            angle_tol_rad: 0.004,
            min_separation_rad: 0.02,
            max_fov_rad: PI,
            residual_tol_rad: 0.006,
            min_matched_stars: 3,
        }
    }
}

impl StarTrackerConfig {
    /// Validates tolerances, angular bounds, and minimum star count.
    pub fn validate(&self) -> Result<(), StarTrackerError> {
        let vals = [self.angle_tol_rad, self.min_separation_rad, self.max_fov_rad, self.residual_tol_rad];
        if vals.iter().any(|v| !v.is_finite()) {
            return Err(StarTrackerError::NonFiniteInput);
        }
        if self.angle_tol_rad <= 0.0 || self.residual_tol_rad <= 0.0 {
            return Err(StarTrackerError::InvalidConfig("tolerances must be positive"));
        }
        if self.min_separation_rad <= 0.0 || self.min_separation_rad >= self.max_fov_rad || self.max_fov_rad > PI {
            return Err(StarTrackerError::InvalidConfig("invalid separation or fov range"));
        }
        if self.min_matched_stars < 3 {
            return Err(StarTrackerError::InvalidConfig("min_matched_stars must be >= 3"));
        }
        Ok(())
    }
}

/// Normalizes a finite 3D vector to unit length.
pub fn normalize_vec(v: Vec3) -> Result<Vec3, StarTrackerError> {
    if !v.x.is_finite() || !v.y.is_finite() || !v.z.is_finite() {
        return Err(StarTrackerError::NonFiniteInput);
    }
    let n = v.norm();
    if n < 1e-12 {
        return Err(StarTrackerError::DegenerateVector);
    }
    Ok(v.scale(1.0 / n))
}

fn cross_vec(a: Vec3, b: Vec3) -> Vec3 {
    Vec3::new(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x)
}

/// Computes numerically accurate angular separation in `[0, PI]` radians.
pub fn angular_separation_rad(a: Vec3, b: Vec3) -> Result<f64, StarTrackerError> {
    let ua = normalize_vec(a)?;
    let ub = normalize_vec(b)?;
    Ok(cross_vec(ua, ub).norm().atan2(ua.dot(ub)))
}
