//! Numerically-stable streaming Welford online statistics and Chan parallel-merge.

use std::fmt;

/// Errors returned by [`WelfordStats`] operations.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WelfordError {
    /// Input sample was NaN or infinite.
    NonFiniteInput,
    /// Not enough samples to compute the requested statistic.
    InsufficientSamples,
}

impl fmt::Display for WelfordError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NonFiniteInput => write!(f, "sample must be finite"),
            Self::InsufficientSamples => write!(f, "insufficient samples"),
        }
    }
}

impl std::error::Error for WelfordError {}

/// Streaming Welford accumulator for mean, variance, min, and max.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WelfordStats {
    count: u64,
    mean: f64,
    m2: f64,
    min: f64,
    max: f64,
}

impl Default for WelfordStats {
    fn default() -> Self {
        Self::new()
    }
}

impl WelfordStats {
    /// Creates an empty [`WelfordStats`] accumulator.
    #[must_use]
    pub const fn new() -> Self {
        Self { count: 0, mean: 0.0, m2: 0.0, min: f64::INFINITY, max: f64::NEG_INFINITY }
    }

    /// Returns the number of accumulated samples.
    #[must_use]
    pub const fn count(&self) -> u64 {
        self.count
    }

    /// Returns `true` if no samples have been accumulated.
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.count == 0
    }
}

pub(crate) fn validate_finite(value: f64) -> Result<f64, WelfordError> {
    if value.is_finite() { Ok(value) } else { Err(WelfordError::NonFiniteInput) }
}
