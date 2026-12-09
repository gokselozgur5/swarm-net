//! 3D local terrain plane normal and landing-tilt hazard classifier.

/// A 3D ground elevation sample in meters.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GroundSample {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

/// Configuration for terrain slope hazard classification.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SlopeHazardConfig {
    pub max_safe_tilt_deg: f64,
    pub min_normal_norm: f64,
}

impl Default for SlopeHazardConfig {
    fn default() -> Self {
        Self {
            max_safe_tilt_deg: 15.0,
            min_normal_norm: 1e-6,
        }
    }
}

/// Errors returned when terrain slope cannot be classified.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SlopeHazardError {
    InsufficientSamples,
    NonFiniteCoordinate,
    InvalidThreshold,
    DegeneratePlane,
}

/// Classification result for a local terrain patch.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SlopeHazardResult {
    pub normal: [f64; 3],
    pub tilt_deg: f64,
    pub is_hazard: bool,
}
