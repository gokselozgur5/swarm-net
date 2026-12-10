//! Deterministic token-bucket telemetry bandwidth rate shaper.

/// Errors returned by [`TokenBucketShaper`] operations.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum TokenBucketError {
    InvalidCapacity,
    InvalidRate,
    InvalidTokens,
    NegativeDeltaTime,
}

/// Configuration for a deterministic token bucket shaper.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TokenBucketConfig {
    pub capacity: f64,
    pub refill_rate_per_sec: f64,
}

/// Deterministic token-bucket rate limiter with fractional refill.
#[derive(Debug, Clone, PartialEq)]
pub struct TokenBucketShaper {
    capacity: f64,
    refill_rate_per_sec: f64,
    tokens: f64,
}

impl TokenBucketShaper {
    /// Creates a full token bucket after validating capacity and rate.
    pub fn new(config: TokenBucketConfig) -> Result<Self, TokenBucketError> {
        if !config.capacity.is_finite() || config.capacity <= 0.0 {
            return Err(TokenBucketError::InvalidCapacity);
        }
        if !config.refill_rate_per_sec.is_finite() || config.refill_rate_per_sec <= 0.0 {
            return Err(TokenBucketError::InvalidRate);
        }
        Ok(Self {
            capacity: config.capacity,
            refill_rate_per_sec: config.refill_rate_per_sec,
            tokens: config.capacity,
        })
    }

    /// Returns the currently available token count.
    pub fn available_tokens(&self) -> f64 {
        self.tokens
    }
}
