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

    /// Returns the current retry attempt count.
    pub fn attempt(&self) -> u32 {
        self.attempt
    }

    /// Resets attempt counter and decorrelated state while preserving config.
    pub fn reset(&mut self) {
        self.attempt = 0;
        self.last_delay_ms = self.config.base_ms;
    }

    /// Advances deterministic xorshift64 PRNG and returns a unit float in [0.0, 1.0].
    fn next_unit_f64(&mut self) -> f64 {
        let mut x = self.rng_state;
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        self.rng_state = x;
        (x >> 11) as f64 / ((1u64 << 53) - 1) as f64
    }

    /// Computes capped exponential delay and samples uniform full jitter in [0, cap].
    pub fn next_full_jitter(&mut self) -> f64 {
        let exp = self.config.base_ms * self.config.factor.powi(self.attempt.min(62) as i32);
        let cap = exp.min(self.config.max_ms);
        self.attempt = self.attempt.saturating_add(1);
        let delay = cap * self.next_unit_f64();
        self.last_delay_ms = delay;
        delay
    }

    /// Computes decorrelated jitter bounded between base_ms and max_ms.
    pub fn next_decorrelated_jitter(&mut self) -> f64 {
        let upper = (self.last_delay_ms * self.config.factor).min(self.config.max_ms);
        let low = self.config.base_ms.min(upper);
        self.attempt = self.attempt.saturating_add(1);
        let delay = low + (upper - low) * self.next_unit_f64();
        self.last_delay_ms = delay;
        delay
    }
}
