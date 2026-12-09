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
            return Err(FeedforwardError::InvalidJitterThreshold(
                cfg.jitter_threshold,
            ));
        }
        if !cfg.transition.is_finite() || !(0.0..=1.0).contains(&cfg.transition) {
            return Err(FeedforwardError::InvalidTransition(cfg.transition));
        }
        Ok(Self {
            cfg,
            prev_setpoint: None,
            filtered_ff: 0.0,
        })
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

#[cfg(test)]
mod tests {
    use super::*;

    fn base_cfg() -> FeedforwardConfig {
        FeedforwardConfig {
            gain: 0.5,
            smooth_cutoff_hz: 0.0,
            jitter_threshold: 0.0,
            transition: 0.0,
        }
    }

    #[test]
    fn guards_reject_invalid_params_and_inputs() {
        assert!(matches!(
            SetpointFeedforward::new(FeedforwardConfig {
                gain: -0.1,
                ..base_cfg()
            }),
            Err(FeedforwardError::InvalidGain(_))
        ));
        assert!(matches!(
            SetpointFeedforward::new(FeedforwardConfig {
                transition: 1.2,
                ..base_cfg()
            }),
            Err(FeedforwardError::InvalidTransition(_))
        ));
        let mut ff = SetpointFeedforward::new(base_cfg()).unwrap();
        assert!(matches!(
            ff.update(f64::NAN, 0.01),
            Err(FeedforwardError::InvalidSetpoint(_))
        ));
        assert!(matches!(
            ff.update(0.1, 0.0),
            Err(FeedforwardError::InvalidDt(_))
        ));
    }

    #[test]
    fn derivative_jitter_lpf_and_transition_work() {
        let mut ff = SetpointFeedforward::new(base_cfg()).unwrap();
        assert_eq!(ff.update(0.0, 0.01).unwrap(), 0.0);
        assert!((ff.update(0.1, 0.01).unwrap() - 5.0).abs() < 1e-9);

        let mut jitter = SetpointFeedforward::new(FeedforwardConfig {
            jitter_threshold: 0.1,
            ..base_cfg()
        })
        .unwrap();
        jitter.update(0.0, 0.01).unwrap();
        assert!((jitter.update(0.05, 0.01).unwrap() - 1.25).abs() < 1e-9);

        let mut trans = SetpointFeedforward::new(FeedforwardConfig {
            transition: 0.5,
            ..base_cfg()
        })
        .unwrap();
        trans.update(-0.1, 0.01).unwrap();
        assert!((trans.update(0.0, 0.01).unwrap() - 2.5).abs() < 1e-9);

        let mut lpf = SetpointFeedforward::new(FeedforwardConfig {
            smooth_cutoff_hz: 20.0,
            ..base_cfg()
        })
        .unwrap();
        lpf.update(0.0, 0.01).unwrap();
        let out = lpf.update(0.1, 0.01).unwrap();
        assert!(out > 0.0 && out < 5.0);
        lpf.reset();
        assert_eq!(lpf.update(0.2, 0.01).unwrap(), 0.0);
    }
}
