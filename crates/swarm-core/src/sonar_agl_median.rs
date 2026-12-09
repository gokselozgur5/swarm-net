//! Tilt-compensated sonar/laser rangefinder AGL spike-rejecting median filter.

use std::collections::VecDeque;

#[derive(Debug, Clone, PartialEq)]
pub struct SonarAglConfig {
    pub window_size: usize,
    pub min_range_m: f64,
    pub max_range_m: f64,
    pub max_tilt_rad: f64,
}

#[derive(Debug, Clone, PartialEq)]
pub struct SonarAglOutput {
    pub raw_slant_m: f64,
    pub median_slant_m: f64,
    pub agl_m: f64,
    pub valid: bool,
}

#[derive(Debug, Clone, PartialEq)]
pub enum SonarAglError {
    InvalidWindowSize,
    InvalidRangeBounds,
    InvalidMaxTilt,
    NonFiniteInput,
}

#[derive(Debug, Clone)]
pub struct SonarAglFilter {
    config: SonarAglConfig,
    window: VecDeque<f64>,
}

impl SonarAglFilter {
    pub fn new(config: SonarAglConfig) -> Result<Self, SonarAglError> {
        if config.window_size == 0 {
            return Err(SonarAglError::InvalidWindowSize);
        }
        if !config.min_range_m.is_finite()
            || !config.max_range_m.is_finite()
            || config.min_range_m < 0.0
            || config.min_range_m >= config.max_range_m
        {
            return Err(SonarAglError::InvalidRangeBounds);
        }
        if !config.max_tilt_rad.is_finite()
            || config.max_tilt_rad <= 0.0
            || config.max_tilt_rad >= std::f64::consts::FRAC_PI_2
        {
            return Err(SonarAglError::InvalidMaxTilt);
        }
        Ok(Self {
            window: VecDeque::with_capacity(config.window_size),
            config,
        })
    }
}
