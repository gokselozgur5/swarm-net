//! Deterministic exponential backoff retry scheduler with jitter.

/// Configuration for exponential backoff with deterministic jitter.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BackoffConfig {
    pub base_ms: f64,
    pub max_ms: f64,
    pub factor: f64,
    pub seed: u64,
}

/// Validation errors for [`BackoffConfig`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BackoffError {
    InvalidBase,
    InvalidMax,
    InvalidFactor,
    MaxBelowBase,
}

/// Deterministic exponential backoff scheduler with full/decorrelated jitter.
#[derive(Debug, Clone, PartialEq)]
pub struct JitterBackoffTimer {
    config: BackoffConfig,
    attempt: u32,
    rng_state: u64,
    last_delay_ms: f64,
}

impl JitterBackoffTimer {
    /// Creates a new scheduler after validating finite positive bounds.
    pub fn new(config: BackoffConfig) -> Result<Self, BackoffError> {
        if !config.base_ms.is_finite() || config.base_ms <= 0.0 {
            return Err(BackoffError::InvalidBase);
        }
        if !config.max_ms.is_finite() || config.max_ms <= 0.0 {
            return Err(BackoffError::InvalidMax);
        }
        if !config.factor.is_finite() || config.factor < 1.0 {
            return Err(BackoffError::InvalidFactor);
        }
        if config.max_ms < config.base_ms {
            return Err(BackoffError::MaxBelowBase);
        }
        let rng_state = if config.seed == 0 { 0x9e37_79b9_7f4a_7c15 } else { config.seed };
        Ok(Self { config, attempt: 0, rng_state, last_delay_ms: config.base_ms })
    }
}
