//! Exponentially-weighted moving average (EWMA) online mean, variance, and z-score tracker.

/// Validation and runtime errors for [`EwmaVarianceTracker`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum EwmaError {
    /// Smoothing factor `alpha` must be finite and in `(0.0, 1.0]`.
    InvalidAlpha(f64),
    /// Anomaly z-score threshold must be finite and strictly positive.
    InvalidThreshold(f64),
    /// Input sample must be finite (not NaN or infinity).
    NonFiniteSample(f64),
}

/// Configuration for [`EwmaVarianceTracker`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EwmaConfig {
    /// Smoothing factor in `(0.0, 1.0]`.
    pub alpha: f64,
    /// Positive z-score threshold for anomaly flagging.
    pub z_threshold: f64,
}

impl EwmaConfig {
    /// Validate configuration parameters.
    pub fn validate(&self) -> Result<(), EwmaError> {
        if !self.alpha.is_finite() || self.alpha <= 0.0 || self.alpha > 1.0 {
            return Err(EwmaError::InvalidAlpha(self.alpha));
        }
        if !self.z_threshold.is_finite() || self.z_threshold <= 0.0 {
            return Err(EwmaError::InvalidThreshold(self.z_threshold));
        }
        Ok(())
    }
}

/// Snapshot returned after each sample update.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EwmaReading {
    pub mean: f64,
    pub variance: f64,
    pub std_dev: f64,
    pub z_score: f64,
    pub is_anomaly: bool,
    pub count: u64,
}

/// Online EWMA mean, variance, standard deviation, and z-score anomaly tracker.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EwmaVarianceTracker {
    config: EwmaConfig,
    mean: f64,
    variance: f64,
    count: u64,
}
