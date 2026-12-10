//! Lightweight 2-state constant-velocity alpha-beta tracking filter.

/// Errors returned by [`AlphaBetaTracker`] operations.
#[derive(Debug, Clone, PartialEq)]
pub enum AlphaBetaError {
    InvalidAlpha(f64),
    InvalidBeta(f64),
    InvalidDt(f64),
    NonFiniteInput(&'static str),
}

/// Tuning gains for the alpha-beta tracker.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AlphaBetaConfig {
    pub alpha: f64,
    pub beta: f64,
}

impl AlphaBetaConfig {
    /// Validate that `alpha` and `beta` are finite and in `(0.0, 1.0]`.
    pub fn validate(&self) -> Result<(), AlphaBetaError> {
        if !self.alpha.is_finite() || self.alpha <= 0.0 || self.alpha > 1.0 {
            return Err(AlphaBetaError::InvalidAlpha(self.alpha));
        }
        if !self.beta.is_finite() || self.beta <= 0.0 || self.beta > 1.0 {
            return Err(AlphaBetaError::InvalidBeta(self.beta));
        }
        Ok(())
    }
}

/// Current 2-state estimate of position and velocity.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AlphaBetaState {
    pub position: f64,
    pub velocity: f64,
}

/// Constant-velocity alpha-beta tracking filter.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AlphaBetaTracker {
    config: AlphaBetaConfig,
    state: AlphaBetaState,
    initialized: bool,
}
