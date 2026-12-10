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

/// Fits an ordinary least-squares line `y = slope * x + intercept` to `(x, y)` points.
pub fn fit_linear_regression(
    points: &[(f64, f64)],
) -> Result<LinearRegressionResult, LinearRegressionError> {
    validate_points(points)?;
    let n = points.len() as f64;
    let mean_x = points.iter().map(|&(x, _)| x).sum::<f64>() / n;
    let mean_y = points.iter().map(|&(_, y)| y).sum::<f64>() / n;
    let mut sxx = 0.0;
    let mut sxy = 0.0;
    let mut sst = 0.0;
    for &(x, y) in points {
        let dx = x - mean_x;
        let dy = y - mean_y;
        sxx += dx * dx;
        sxy += dx * dy;
        sst += dy * dy;
    }
    let slope = sxy / sxx;
    let intercept = mean_y - slope * mean_x;
    let sse: f64 = points
        .iter()
        .map(|&(x, y)| (y - (slope * x + intercept)).powi(2))
        .sum();
    let r_squared = if sst <= f64::EPSILON {
        1.0
    } else {
        (1.0 - sse / sst).clamp(0.0, 1.0)
    };
    let rmse = (sse / n).sqrt();
    Ok(LinearRegressionResult {
        slope,
        intercept,
        r_squared,
        rmse,
        sample_count: points.len(),
    })
}

/// Predicts `y` for a given `x` using a fitted linear regression model.
pub fn predict_y(model: &LinearRegressionResult, x: f64) -> Result<f64, LinearRegressionError> {
    if !x.is_finite() {
        return Err(LinearRegressionError::NonFiniteInput);
    }
    Ok(model.slope * x + model.intercept)
}
