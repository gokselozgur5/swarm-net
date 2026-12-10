use std::fmt;

/// Direction of a detected CUSUM step change or bias drift.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DriftDirection {
    None,
    Positive,
    Negative,
}

/// Configuration for the two-sided Page CUSUM detector.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CusumConfig {
    pub target_mean: f64,
    pub slack: f64,
    pub threshold: f64,
}

/// Validation and runtime errors for [`CusumDetector`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CusumError {
    NonFiniteInput,
    NegativeSlack,
    NonPositiveThreshold,
}

impl fmt::Display for CusumError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NonFiniteInput => write!(f, "non-finite input"),
            Self::NegativeSlack => write!(f, "slack must be non-negative"),
            Self::NonPositiveThreshold => write!(f, "threshold must be positive"),
        }
    }
}

impl std::error::Error for CusumError {}

/// Two-sided Page CUSUM cumulative-sum change detector.
#[derive(Debug, Clone)]
pub struct CusumDetector {
    config: CusumConfig,
    upper: f64,
    lower: f64,
    samples: u64,
}

impl CusumDetector {
    /// Creates a new detector after validating configuration parameters.
    pub fn new(config: CusumConfig) -> Result<Self, CusumError> {
        if !config.target_mean.is_finite()
            || !config.slack.is_finite()
            || !config.threshold.is_finite()
        {
            return Err(CusumError::NonFiniteInput);
        }
        if config.slack < 0.0 {
            return Err(CusumError::NegativeSlack);
        }
        if config.threshold <= 0.0 {
            return Err(CusumError::NonPositiveThreshold);
        }
        Ok(Self {
            config,
            upper: 0.0,
            lower: 0.0,
            samples: 0,
        })
    }

    /// Feeds one sample and returns any detected drift direction.
    pub fn update(&mut self, value: f64) -> Result<DriftDirection, CusumError> {
        if !value.is_finite() {
            return Err(CusumError::NonFiniteInput);
        }
        let diff = value - self.config.target_mean;
        self.upper = (self.upper + diff - self.config.slack).max(0.0);
        self.lower = (self.lower - diff - self.config.slack).max(0.0);
        self.samples += 1;
        if self.upper > self.config.threshold {
            Ok(DriftDirection::Positive)
        } else if self.lower > self.config.threshold {
            Ok(DriftDirection::Negative)
        } else {
            Ok(DriftDirection::None)
        }
    }

    /// Resets upper/lower accumulators and sample count to zero.
    pub fn reset(&mut self) {
        self.upper = 0.0;
        self.lower = 0.0;
        self.samples = 0;
    }

    pub fn upper(&self) -> f64 {
        self.upper
    }

    pub fn lower(&self) -> f64 {
        self.lower
    }

    pub fn samples(&self) -> u64 {
        self.samples
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cfg() -> CusumConfig {
        CusumConfig {
            target_mean: 10.0,
            slack: 0.5,
            threshold: 3.0,
        }
    }

    #[test]
    fn rejects_invalid_config() {
        assert_eq!(
            CusumDetector::new(CusumConfig {
                target_mean: f64::NAN,
                ..cfg()
            })
            .unwrap_err(),
            CusumError::NonFiniteInput
        );
        assert_eq!(
            CusumDetector::new(CusumConfig {
                slack: -0.1,
                ..cfg()
            })
            .unwrap_err(),
            CusumError::NegativeSlack
        );
        assert_eq!(
            CusumDetector::new(CusumConfig {
                threshold: 0.0,
                ..cfg()
            })
            .unwrap_err(),
            CusumError::NonPositiveThreshold
        );
    }

    #[test]
    fn detects_positive_and_negative_drift_and_resets() {
        let mut det = CusumDetector::new(cfg()).unwrap();
        assert_eq!(det.update(10.3).unwrap(), DriftDirection::None);
        assert_eq!(det.update(12.0).unwrap(), DriftDirection::None);
        assert_eq!(det.update(12.5).unwrap(), DriftDirection::Positive);
        assert!(det.upper() > 3.0);
        det.reset();
        assert_eq!(det.samples(), 0);
        assert_eq!(det.update(8.0).unwrap(), DriftDirection::None);
        assert_eq!(det.update(7.5).unwrap(), DriftDirection::Negative);
        assert_eq!(
            det.update(f64::INFINITY).unwrap_err(),
            CusumError::NonFiniteInput
        );
        assert_eq!(det.samples(), 2);
    }
}
