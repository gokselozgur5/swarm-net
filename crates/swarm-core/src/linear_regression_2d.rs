//! Ordinary least-squares 1D linear trend fitter for battery-drain and drift forecasting.

use std::fmt;

/// Errors returned by 2D linear regression fitting.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LinearRegressionError {
    /// Fewer than two `(x, y)` points were provided.
    TooFewPoints,
    /// At least one coordinate is NaN or infinite.
    NonFiniteInput,
    /// All `x` values are identical (zero variance).
    ZeroXVariance,
}

impl fmt::Display for LinearRegressionError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::TooFewPoints => write!(f, "at least two points are required"),
            Self::NonFiniteInput => write!(f, "all coordinates must be finite"),
            Self::ZeroXVariance => write!(f, "x values must have non-zero variance"),
        }
    }
}

impl std::error::Error for LinearRegressionError {}

/// Fitted ordinary least-squares linear trend model.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LinearRegressionResult {
    pub slope: f64,
    pub intercept: f64,
    pub r_squared: f64,
    pub rmse: f64,
    pub sample_count: usize,
}

/// Validates that `points` has at least two finite points with non-zero x-variance.
pub fn validate_points(points: &[(f64, f64)]) -> Result<(), LinearRegressionError> {
    if points.len() < 2 {
        return Err(LinearRegressionError::TooFewPoints);
    }
    for &(x, y) in points {
        if !x.is_finite() || !y.is_finite() {
            return Err(LinearRegressionError::NonFiniteInput);
        }
    }
    let n = points.len() as f64;
    let mean_x = points.iter().map(|&(x, _)| x).sum::<f64>() / n;
    let sxx = points.iter().map(|&(x, _)| (x - mean_x).powi(2)).sum::<f64>();
    if sxx <= f64::EPSILON {
        return Err(LinearRegressionError::ZeroXVariance);
    }
    Ok(())
}
