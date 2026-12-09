//! Rotated rectangular ROI boustrophedon (lawnmower) aerial survey generator.

use std::fmt;

/// Errors returned when validating or generating a survey plan.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum SurveyError {
    /// One or more numeric parameters are NaN or infinite.
    NonFiniteParameter,
    /// Width, height, or lane spacing is not strictly positive.
    NonPositiveDimension,
    /// Overshoot margin is negative.
    NegativeOvershoot,
}

impl fmt::Display for SurveyError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NonFiniteParameter => write!(f, "survey parameters must be finite"),
            Self::NonPositiveDimension => {
                write!(f, "width, height, and lane_spacing must be positive")
            }
            Self::NegativeOvershoot => write!(f, "overshoot_m must be non-negative"),
        }
    }
}

impl std::error::Error for SurveyError {}

/// Configuration for a rotated rectangular boustrophedon survey.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SurveyConfig {
    pub center_x: f64,
    pub center_y: f64,
    pub width_m: f64,
    pub height_m: f64,
    pub lane_spacing_m: f64,
    pub heading_rad: f64,
    pub overshoot_m: f64,
}

impl SurveyConfig {
    /// Validates all survey configuration parameters.
    pub fn validate(&self) -> Result<(), SurveyError> {
        let vals = [
            self.center_x,
            self.center_y,
            self.width_m,
            self.height_m,
            self.lane_spacing_m,
            self.heading_rad,
            self.overshoot_m,
        ];
        if vals.iter().any(|v| !v.is_finite()) {
            return Err(SurveyError::NonFiniteParameter);
        }
        if self.width_m <= 0.0 || self.height_m <= 0.0 || self.lane_spacing_m <= 0.0 {
            return Err(SurveyError::NonPositiveDimension);
        }
        if self.overshoot_m < 0.0 {
            return Err(SurveyError::NegativeOvershoot);
        }
        Ok(())
    }
}
