//! Nonlinear Stanley cross-track and heading-error steering controller.

use core::f64::consts::PI;

/// Configuration for the Stanley path tracker.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StanleyConfig {
    pub cross_track_gain: f64,
    pub softening_speed: f64,
    pub curvature_gain: f64,
    pub max_steer_rad: f64,
}

/// Validation and runtime errors for the Stanley path tracker.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StanleyError {
    NonFiniteInput,
    InvalidGain,
    InvalidMaxSteer,
}

/// Validate Stanley configuration parameters.
pub fn validate_stanley_config(cfg: &StanleyConfig) -> Result<(), StanleyError> {
    if !cfg.cross_track_gain.is_finite()
        || !cfg.softening_speed.is_finite()
        || !cfg.curvature_gain.is_finite()
        || !cfg.max_steer_rad.is_finite()
    {
        return Err(StanleyError::NonFiniteInput);
    }
    if cfg.cross_track_gain <= 0.0 || cfg.softening_speed <= 0.0 || cfg.curvature_gain < 0.0 {
        return Err(StanleyError::InvalidGain);
    }
    if cfg.max_steer_rad <= 0.0 || cfg.max_steer_rad > PI {
        return Err(StanleyError::InvalidMaxSteer);
    }
    Ok(())
}
