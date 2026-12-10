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

    /// Advances the bucket by `dt_sec`, capping tokens at `capacity`.
    pub fn refill(&mut self, dt_sec: f64) -> Result<f64, TokenBucketError> {
        if !dt_sec.is_finite() || dt_sec < 0.0 {
            return Err(TokenBucketError::NegativeDeltaTime);
        }
        self.tokens = (self.tokens + dt_sec * self.refill_rate_per_sec).min(self.capacity);
        Ok(self.tokens)
    }

    /// Attempts to consume `amount` tokens after refilling by `dt_sec`.
    pub fn try_consume(&mut self, amount: f64, dt_sec: f64) -> Result<bool, TokenBucketError> {
        if !amount.is_finite() || amount <= 0.0 {
            return Err(TokenBucketError::InvalidTokens);
        }
        self.refill(dt_sec)?;
        if amount > self.capacity || self.tokens < amount {
            return Ok(false);
        }
        self.tokens -= amount;
        Ok(true)
    }

    /// Returns seconds needed until `amount` tokens are available.
    pub fn time_until_available(&self, amount: f64) -> Result<f64, TokenBucketError> {
        if !amount.is_finite() || amount <= 0.0 {
            return Err(TokenBucketError::InvalidTokens);
        }
        if amount > self.capacity {
            return Ok(f64::INFINITY);
        }
        let deficit = (amount - self.tokens).max(0.0);
        Ok(deficit / self.refill_rate_per_sec)
    }
}
