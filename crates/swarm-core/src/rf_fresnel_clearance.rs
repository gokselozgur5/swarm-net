//! RF first Fresnel zone radius, Earth-bulge drop, and 60% clearance margin calculator.

const SPEED_OF_LIGHT_MPS: f64 = 299_792_458.0;
const EARTH_RADIUS_M: f64 = 6_371_000.0;
const MIN_CLEARANCE_FRACTION: f64 = 0.60;

/// Input parameters for an RF link Fresnel clearance evaluation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FresnelConfig {
    pub frequency_hz: f64,
    pub d1_m: f64,
    pub d2_m: f64,
    pub obstacle_clearance_m: f64,
    pub k_factor: f64,
}

/// Computed Fresnel zone radius, Earth-bulge curvature drop, and clearance margin.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FresnelResult {
    pub radius_m: f64,
    pub earth_bulge_m: f64,
    pub required_clearance_m: f64,
    pub effective_clearance_m: f64,
    pub clearance_ratio: f64,
    pub has_60pct_clearance: bool,
}

/// Validation errors for RF Fresnel clearance inputs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FresnelError {
    InvalidFrequency,
    InvalidDistance,
    InvalidObstacleClearance,
    InvalidKFactor,
}

/// Validates that all Fresnel configuration parameters are finite and within physical bounds.
pub fn validate_config(cfg: &FresnelConfig) -> Result<(), FresnelError> {
    if !cfg.frequency_hz.is_finite() || cfg.frequency_hz <= 0.0 {
        return Err(FresnelError::InvalidFrequency);
    }
    if !cfg.d1_m.is_finite() || cfg.d1_m <= 0.0 || !cfg.d2_m.is_finite() || cfg.d2_m <= 0.0 {
        return Err(FresnelError::InvalidDistance);
    }
    if !cfg.obstacle_clearance_m.is_finite() {
        return Err(FresnelError::InvalidObstacleClearance);
    }
    if !cfg.k_factor.is_finite() || cfg.k_factor <= 0.0 {
        return Err(FresnelError::InvalidKFactor);
    }
    Ok(())
}
