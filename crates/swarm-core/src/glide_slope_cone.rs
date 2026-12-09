/// Errors returned by glide-slope reachability calculations.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GlideSlopeError {
    InvalidLdRatio,
    InvalidAirspeed,
    InvalidAltitude,
    InvalidHeadwind,
    InvalidDistance,
}

/// Configuration for unpowered fixed-wing glide calculations.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GlideSlopeConfig {
    pub ld_ratio: f64,
    pub airspeed_mps: f64,
    pub headwind_mps: f64,
}

/// Result of a glide-slope reachability and margin evaluation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GlideSlopeResult {
    pub glide_range_m: f64,
    pub required_altitude_m: f64,
    pub arrival_margin_m: f64,
    pub reachable: bool,
}

/// Validates glide configuration parameters.
pub fn validate_glide_config(cfg: &GlideSlopeConfig) -> Result<(), GlideSlopeError> {
    if !cfg.ld_ratio.is_finite() || cfg.ld_ratio <= 0.0 {
        return Err(GlideSlopeError::InvalidLdRatio);
    }
    if !cfg.airspeed_mps.is_finite() || cfg.airspeed_mps <= 0.0 {
        return Err(GlideSlopeError::InvalidAirspeed);
    }
    if !cfg.headwind_mps.is_finite() {
        return Err(GlideSlopeError::InvalidHeadwind);
    }
    Ok(())
}
