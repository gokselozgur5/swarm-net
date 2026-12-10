//! RC transmitter PWM channel failsafe detector and neutral-stick fallback.

/// Configuration for RC PWM failsafe detection.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RcFailsafeConfig {
    /// Minimum valid PWM pulse width in microseconds (typically 1000.0).
    pub pwm_min_us: f64,
    /// Maximum valid PWM pulse width in microseconds (typically 2000.0).
    pub pwm_max_us: f64,
    /// Throttle failsafe threshold in microseconds (e.g., 950.0).
    pub failsafe_throttle_us: f64,
    /// Signal-loss timeout in seconds.
    pub timeout_sec: f64,
}

impl Default for RcFailsafeConfig {
    fn default() -> Self {
        Self {
            pwm_min_us: 1000.0,
            pwm_max_us: 2000.0,
            failsafe_throttle_us: 950.0,
            timeout_sec: 1.0,
        }
    }
}

/// Output state of the RC channel failsafe detector.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RcFailsafeOutput {
    pub in_failsafe: bool,
    pub reason: Option<&'static str>,
    pub throttle_norm: f64,
    pub roll_norm: f64,
    pub pitch_norm: f64,
    pub yaw_norm: f64,
}

/// Validates configuration bounds and returns an error message on invalid values.
pub fn validate_config(cfg: &RcFailsafeConfig) -> Result<(), &'static str> {
    if !cfg.pwm_min_us.is_finite()
        || !cfg.pwm_max_us.is_finite()
        || !cfg.failsafe_throttle_us.is_finite()
        || !cfg.timeout_sec.is_finite()
    {
        return Err("config values must be finite");
    }
    if cfg.pwm_min_us >= cfg.pwm_max_us {
        return Err("pwm_min_us must be less than pwm_max_us");
    }
    if cfg.timeout_sec <= 0.0 {
        return Err("timeout_sec must be positive");
    }
    Ok(())
}
