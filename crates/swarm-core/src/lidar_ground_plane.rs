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

/// Safety thresholds for approving a fitted LiDAR ground patch for landing.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LandingSafetyConfig {
    pub max_tilt_deg: f64,
    pub max_roughness_rms_m: f64,
    pub min_inlier_ratio: f64,
    pub min_inliers: usize,
}

impl Default for LandingSafetyConfig {
    fn default() -> Self {
        Self { max_tilt_deg: 12.0, max_roughness_rms_m: 0.06, min_inlier_ratio: 0.60, min_inliers: 6 }
    }
}

impl LandingSafetyConfig {
    /// Validates finite landing slope, roughness, and inlier support bounds.
    pub fn validate(&self) -> Result<(), GroundPlaneError> {
        if !self.max_tilt_deg.is_finite() || !(0.0..90.0).contains(&self.max_tilt_deg) {
            return Err(GroundPlaneError::InvalidConfig("max_tilt_deg must be in [0, 90)"));
        }
        if !self.max_roughness_rms_m.is_finite() || self.max_roughness_rms_m < 0.0 {
            return Err(GroundPlaneError::InvalidConfig("max_roughness_rms_m must be non-negative"));
        }
        if !self.min_inlier_ratio.is_finite() || !(0.0..=1.0).contains(&self.min_inlier_ratio) {
            return Err(GroundPlaneError::InvalidConfig("min_inlier_ratio must be in [0, 1]"));
        }
        if self.min_inliers < 3 {
            return Err(GroundPlaneError::InvalidConfig("min_inliers must be at least 3"));
        }
        Ok(())
    }
}

/// Best-fit ground plane and inlier statistics from deterministic RANSAC.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GroundPlaneEstimate {
    pub plane: PlaneModel,
    pub inlier_count: usize,
    pub total_points: usize,
    pub inlier_ratio: f64,
    pub roughness_rms_m: f64,
    pub max_inlier_error_m: f64,
    pub centroid: Vec3,
}

/// Primary rejection cause when a candidate landing patch fails safety checks.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LandingRejection {
    InsufficientInliers,
    LowInlierRatio,
    ExcessiveTilt,
    ExcessiveRoughness,
}

/// Complete landing site safety verdict combining RANSAC fit and safety limits.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LandingAssessment {
    pub safe: bool,
    pub estimate: GroundPlaneEstimate,
    pub rejection: Option<LandingRejection>,
}

fn cross(a: Vec3, b: Vec3) -> Vec3 {
    Vec3::new(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x)
}

/// Fits an upward-oriented plane through three points, returning `None` if collinear.
pub fn fit_plane_from_three_points(
    p0: Vec3,
    p1: Vec3,
    p2: Vec3,
    min_cross_norm: f64,
) -> Option<PlaneModel> {
    let raw = cross(p1.sub(p0), p2.sub(p0));
    let norm = raw.norm();
    if !norm.is_finite() || norm <= min_cross_norm {
        return None;
    }
    let mut normal = raw.scale(1.0 / norm);
    if normal.z < 0.0 {
        normal = normal.scale(-1.0);
    }
    let tilt_rad = normal.z.clamp(-1.0, 1.0).acos();
    Some(PlaneModel { normal, d: -normal.dot(p0), tilt_rad, tilt_deg: tilt_rad.to_degrees() })
}
