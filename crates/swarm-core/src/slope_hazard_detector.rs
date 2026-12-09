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

/// Classifies landing-tilt hazard from 3 or more 3D ground elevation samples.
pub fn classify_slope_hazard(
    samples: &[GroundSample],
    config: SlopeHazardConfig,
) -> Result<SlopeHazardResult, SlopeHazardError> {
    if samples.len() < 3 {
        return Err(SlopeHazardError::InsufficientSamples);
    }
    if !config.max_safe_tilt_deg.is_finite()
        || !(0.0..=90.0).contains(&config.max_safe_tilt_deg)
        || !config.min_normal_norm.is_finite()
        || config.min_normal_norm <= 0.0
    {
        return Err(SlopeHazardError::InvalidThreshold);
    }
    for s in samples {
        if !s.x.is_finite() || !s.y.is_finite() || !s.z.is_finite() {
            return Err(SlopeHazardError::NonFiniteCoordinate);
        }
    }
    let p0 = samples[0];
    let mut acc = [0.0_f64; 3];
    for pair in samples[1..].windows(2) {
        let (a, b) = (pair[0], pair[1]);
        let ux = a.x - p0.x;
        let uy = a.y - p0.y;
        let uz = a.z - p0.z;
        let vx = b.x - p0.x;
        let vy = b.y - p0.y;
        let vz = b.z - p0.z;
        acc[0] += uy * vz - uz * vy;
        acc[1] += uz * vx - ux * vz;
        acc[2] += ux * vy - uy * vx;
    }
    let norm = (acc[0] * acc[0] + acc[1] * acc[1] + acc[2] * acc[2]).sqrt();
    if !norm.is_finite() || norm < config.min_normal_norm {
        return Err(SlopeHazardError::DegeneratePlane);
    }
    let sign = if acc[2] < 0.0 { -1.0 } else { 1.0 };
    let normal = [
        sign * acc[0] / norm,
        sign * acc[1] / norm,
        sign * acc[2] / norm,
    ];
    let tilt_deg = normal[2].clamp(-1.0, 1.0).acos().to_degrees();
    Ok(SlopeHazardResult {
        normal,
        tilt_deg,
        is_hazard: tilt_deg > config.max_safe_tilt_deg,
    })
}
