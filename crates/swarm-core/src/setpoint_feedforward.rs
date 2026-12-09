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

    /// Computes feedforward output for normalized stick `setpoint` and step `dt_s`.
    pub fn update(&mut self, setpoint: f64, dt_s: f64) -> Result<f64, FeedforwardError> {
        if !setpoint.is_finite() {
            return Err(FeedforwardError::InvalidSetpoint(setpoint));
        }
        if !dt_s.is_finite() || dt_s <= 0.0 {
            return Err(FeedforwardError::InvalidDt(dt_s));
        }
        let Some(prev) = self.prev_setpoint.replace(setpoint) else {
            return Ok(0.0);
        };
        let delta = setpoint - prev;
        let mut ff = (delta / dt_s) * self.cfg.gain;

        // Attenuate small stick steps to suppress RC link quantization jitter.
        if self.cfg.jitter_threshold > 0.0 {
            let abs_delta = delta.abs();
            if abs_delta < self.cfg.jitter_threshold {
                ff *= abs_delta / self.cfg.jitter_threshold;
            }
        }

        // Smooth feedforward with a first-order low-pass filter when cutoff > 0.
        if self.cfg.smooth_cutoff_hz > 0.0 {
            let rc = 1.0 / (2.0 * std::f64::consts::PI * self.cfg.smooth_cutoff_hz);
            let alpha = dt_s / (rc + dt_s);
            self.filtered_ff += alpha * (ff - self.filtered_ff);
        } else {
            self.filtered_ff = ff;
        }

        // Attenuate feedforward near center stick when transition > 0.
        let mut out = self.filtered_ff;
        if self.cfg.transition > 0.0 {
            let abs_sp = setpoint.abs().min(1.0);
            let scale = (1.0 - self.cfg.transition) + self.cfg.transition * abs_sp;
            out *= scale;
        }
        Ok(out)
    }
}
