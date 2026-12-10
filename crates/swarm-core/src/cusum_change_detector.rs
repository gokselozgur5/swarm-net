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
