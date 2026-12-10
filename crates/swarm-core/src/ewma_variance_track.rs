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

impl EwmaVarianceTracker {
    /// Create a new tracker after validating `config`.
    pub fn new(config: EwmaConfig) -> Result<Self, EwmaError> {
        config.validate()?;
        Ok(Self {
            config,
            mean: 0.0,
            variance: 0.0,
            count: 0,
        })
    }

    /// Reset internal state while keeping the validated configuration.
    pub fn reset(&mut self) {
        self.mean = 0.0;
        self.variance = 0.0;
        self.count = 0;
    }

    /// Return the number of samples processed since creation or last reset.
    pub fn count(&self) -> u64 {
        self.count
    }

    /// Ingest one finite sample and return updated EWMA statistics.
    pub fn update(&mut self, sample: f64) -> Result<EwmaReading, EwmaError> {
        if !sample.is_finite() {
            return Err(EwmaError::NonFiniteSample(sample));
        }
        if self.count == 0 {
            self.mean = sample;
            self.variance = 0.0;
            self.count = 1;
            return Ok(EwmaReading {
                mean: sample,
                variance: 0.0,
                std_dev: 0.0,
                z_score: 0.0,
                is_anomaly: false,
                count: 1,
            });
        }
        let diff = sample - self.mean;
        let incr = self.config.alpha * diff;
        self.mean += incr;
        self.variance = ((1.0 - self.config.alpha) * (self.variance + diff * incr)).max(0.0);
        self.count += 1;
        let std_dev = self.variance.sqrt();
        let z_score = if std_dev > 1e-12 {
            (sample - self.mean) / std_dev
        } else {
            0.0
        };
        let is_anomaly = z_score.abs() >= self.config.z_threshold;
        Ok(EwmaReading {
            mean: self.mean,
            variance: self.variance,
            std_dev,
            z_score,
            is_anomaly,
            count: self.count,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_invalid_config_and_non_finite_samples() {
        assert_eq!(
            EwmaVarianceTracker::new(EwmaConfig {
                alpha: 0.0,
                z_threshold: 3.0
            }),
            Err(EwmaError::InvalidAlpha(0.0))
        );
        assert_eq!(
            EwmaVarianceTracker::new(EwmaConfig {
                alpha: 1.5,
                z_threshold: 3.0
            }),
            Err(EwmaError::InvalidAlpha(1.5))
        );
        assert!(matches!(
            EwmaVarianceTracker::new(EwmaConfig {
                alpha: f64::NAN,
                z_threshold: 3.0
            }),
            Err(EwmaError::InvalidAlpha(_))
        ));
        assert_eq!(
            EwmaVarianceTracker::new(EwmaConfig {
                alpha: 0.2,
                z_threshold: 0.0
            }),
            Err(EwmaError::InvalidThreshold(0.0))
        );
        let mut tracker = EwmaVarianceTracker::new(EwmaConfig {
            alpha: 0.2,
            z_threshold: 3.0,
        })
        .unwrap();
        assert!(matches!(
            tracker.update(f64::INFINITY),
            Err(EwmaError::NonFiniteSample(_))
        ));
    }

    #[test]
    fn tracks_mean_variance_anomaly_and_reset() {
        let mut tracker = EwmaVarianceTracker::new(EwmaConfig {
            alpha: 0.2,
            z_threshold: 2.0,
        })
        .unwrap();
        for _ in 0..20 {
            let r = tracker.update(10.0).unwrap();
            assert!(!r.is_anomaly);
        }
        let spike = tracker.update(50.0).unwrap();
        assert!(spike.is_anomaly && spike.z_score >= 2.0 && tracker.count() == 21);
        tracker.reset();
        assert_eq!(tracker.count(), 0);
        let after_reset = tracker.update(5.0).unwrap();
        assert_eq!(after_reset.mean, 5.0);
        assert_eq!(after_reset.variance, 0.0);
    }
}
