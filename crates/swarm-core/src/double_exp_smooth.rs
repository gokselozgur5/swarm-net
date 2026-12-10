//! Holt's linear double exponential smoothing forecaster.

/// Errors returned by [`DoubleExpSmooth`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum DoubleExpError {
    InvalidAlpha,
    InvalidBeta,
    NonFiniteSample,
}

/// Holt linear double exponential smoothing state and parameters.
#[derive(Debug, Clone, PartialEq)]
pub struct DoubleExpSmooth {
    alpha: f64,
    beta: f64,
    pub level: f64,
    pub trend: f64,
    pub initialized: bool,
    pub count: usize,
}

impl DoubleExpSmooth {
    /// Creates a new forecaster with `alpha` and `beta` in `(0.0, 1.0]`.
    pub fn new(alpha: f64, beta: f64) -> Result<Self, DoubleExpError> {
        if !alpha.is_finite() || alpha <= 0.0 || alpha > 1.0 {
            return Err(DoubleExpError::InvalidAlpha);
        }
        if !beta.is_finite() || beta <= 0.0 || beta > 1.0 {
            return Err(DoubleExpError::InvalidBeta);
        }
        Ok(Self {
            alpha,
            beta,
            level: 0.0,
            trend: 0.0,
            initialized: false,
            count: 0,
        })
    }
}
