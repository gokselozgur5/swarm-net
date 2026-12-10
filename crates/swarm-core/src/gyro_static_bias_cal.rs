//! 3-axis stationary-motion gyroscope bias calibrator with motion guard.

use std::collections::VecDeque;

/// Configuration for [`GyroStaticBiasCal`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GyroBiasConfig {
    pub window_size: usize,
    pub max_variance: f64,
    pub min_samples: usize,
}

/// Validation errors for gyroscope bias calibration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GyroBiasError {
    InvalidConfig,
    NonFiniteSample,
}

/// Current calibration state after processing a sample.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GyroBiasStatus {
    Collecting,
    Converged,
    MotionDetected,
}

/// 3-axis stationary gyroscope bias estimator with variance-based motion reset.
#[derive(Debug, Clone)]
pub struct GyroStaticBiasCal {
    pub(crate) config: GyroBiasConfig,
    pub(crate) window: VecDeque<[f64; 3]>,
    pub(crate) sum: [f64; 3],
    pub(crate) count: usize,
    pub(crate) last_bias: Option<[f64; 3]>,
}

impl GyroStaticBiasCal {
    /// Creates a new calibrator after validating configuration bounds.
    pub fn new(config: GyroBiasConfig) -> Result<Self, GyroBiasError> {
        if config.window_size == 0
            || config.min_samples == 0
            || !config.max_variance.is_finite()
            || config.max_variance <= 0.0
        {
            return Err(GyroBiasError::InvalidConfig);
        }
        Ok(Self {
            config,
            window: VecDeque::with_capacity(config.window_size),
            sum: [0.0; 3],
            count: 0,
            last_bias: None,
        })
    }
}
