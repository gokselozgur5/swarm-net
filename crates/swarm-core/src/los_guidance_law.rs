//! Fossen integral line-of-sight (ILOS) path-following guidance law.

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LosGuidanceConfig {
    pub lookahead_m: f64,
    pub kappa: f64,
    pub max_integral_m: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LosGuidanceError {
    NonFiniteInput,
    InvalidLookahead,
    InvalidGain,
    InvalidIntegralLimit,
    InvalidDt,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct IlosGuidance {
    config: LosGuidanceConfig,
    y_int_m: f64,
}

impl IlosGuidance {
    pub fn new(config: LosGuidanceConfig) -> Result<Self, LosGuidanceError> {
        if !config.lookahead_m.is_finite()
            || !config.kappa.is_finite()
            || !config.max_integral_m.is_finite()
        {
            return Err(LosGuidanceError::NonFiniteInput);
        }
        if config.lookahead_m <= 0.0 {
            return Err(LosGuidanceError::InvalidLookahead);
        }
        if config.kappa < 0.0 {
            return Err(LosGuidanceError::InvalidGain);
        }
        if config.max_integral_m < 0.0 {
            return Err(LosGuidanceError::InvalidIntegralLimit);
        }
        Ok(Self {
            config,
            y_int_m: 0.0,
        })
    }

    pub fn validate_step(
        cross_track_m: f64,
        path_angle_rad: f64,
        dt_s: f64,
    ) -> Result<(), LosGuidanceError> {
        if !cross_track_m.is_finite() || !path_angle_rad.is_finite() || !dt_s.is_finite() {
            return Err(LosGuidanceError::NonFiniteInput);
        }
        if dt_s <= 0.0 {
            return Err(LosGuidanceError::InvalidDt);
        }
        Ok(())
    }

    pub fn integral_state(&self) -> f64 {
        self.y_int_m
    }

    pub fn reset(&mut self) {
        self.y_int_m = 0.0;
    }
}
