//! Iterative shift-and-add CORDIC evaluator for embedded flight controllers.

/// Errors returned by CORDIC evaluation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CordicError {
    /// Input value is NaN or infinite.
    NonFiniteInput,
    /// Iteration count must be between 1 and 52.
    InvalidIterations,
}

/// Configuration for the CORDIC evaluator.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CordicConfig {
    /// Number of CORDIC micro-rotation steps (1..=52).
    pub iterations: usize,
}

impl Default for CordicConfig {
    fn default() -> Self {
        Self { iterations: 24 }
    }
}

/// Result of rotation-mode CORDIC evaluation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SinCosResult {
    pub sin: f64,
    pub cos: f64,
}

/// Result of vectoring-mode CORDIC evaluation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Atan2HypotResult {
    pub angle_rad: f64,
    pub hypot: f64,
}

pub(crate) fn validate_config(config: CordicConfig) -> Result<usize, CordicError> {
    if config.iterations == 0 || config.iterations > 52 {
        return Err(CordicError::InvalidIterations);
    }
    Ok(config.iterations)
}

pub(crate) fn validate_finite(val: f64) -> Result<f64, CordicError> {
    if !val.is_finite() {
        return Err(CordicError::NonFiniteInput);
    }
    Ok(val)
}
