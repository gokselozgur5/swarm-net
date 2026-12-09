//! RC stick-velocity feedforward controller with jitter reduction.

/// Validation and runtime errors for [`SetpointFeedforward`].
#[derive(Debug, Clone, PartialEq)]
pub enum FeedforwardError {
    InvalidGain(f64),
    InvalidCutoff(f64),
    InvalidJitterThreshold(f64),
    InvalidTransition(f64),
    InvalidDt(f64),
    InvalidSetpoint(f64),
}

/// Configuration for [`SetpointFeedforward`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FeedforwardConfig {
    pub gain: f64,
    pub smooth_cutoff_hz: f64,
    pub jitter_threshold: f64,
    pub transition: f64,
}

/// RC stick-velocity feedforward controller.
#[derive(Debug, Clone)]
pub struct SetpointFeedforward {
    cfg: FeedforwardConfig,
    prev_setpoint: Option<f64>,
    filtered_ff: f64,
}

impl SetpointFeedforward {
    /// Creates a new controller after validating configuration parameters.
    pub fn new(cfg: FeedforwardConfig) -> Result<Self, FeedforwardError> {
        if !cfg.gain.is_finite() || cfg.gain < 0.0 {
            return Err(FeedforwardError::InvalidGain(cfg.gain));
        }
        if !cfg.smooth_cutoff_hz.is_finite() || cfg.smooth_cutoff_hz < 0.0 {
            return Err(FeedforwardError::InvalidCutoff(cfg.smooth_cutoff_hz));
        }
        if !cfg.jitter_threshold.is_finite() || cfg.jitter_threshold < 0.0 {
            return Err(FeedforwardError::InvalidJitterThreshold(cfg.jitter_threshold));
        }
        if !cfg.transition.is_finite() || !(0.0..=1.0).contains(&cfg.transition) {
            return Err(FeedforwardError::InvalidTransition(cfg.transition));
        }
        Ok(Self { cfg, prev_setpoint: None, filtered_ff: 0.0 })
    }

    /// Resets internal derivative and filter state.
    pub fn reset(&mut self) {
        self.prev_setpoint = None;
        self.filtered_ff = 0.0;
    }
}
