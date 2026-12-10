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

/// Normalizes a PWM pulse width into [-1.0, 1.0] clamped to [pwm_min_us, pwm_max_us].
pub fn normalize_pwm(pwm_us: f64, cfg: &RcFailsafeConfig) -> f64 {
    let clamped = pwm_us.clamp(cfg.pwm_min_us, cfg.pwm_max_us);
    let span = cfg.pwm_max_us - cfg.pwm_min_us;
    2.0 * ((clamped - cfg.pwm_min_us) / span) - 1.0
}

fn neutral_fallback(reason: &'static str) -> RcFailsafeOutput {
    RcFailsafeOutput {
        in_failsafe: true,
        reason: Some(reason),
        throttle_norm: -1.0,
        roll_norm: 0.0,
        pitch_norm: 0.0,
        yaw_norm: 0.0,
    }
}

/// Evaluates RC PWM channels and elapsed time since last valid frame.
pub fn evaluate_rc_failsafe(
    cfg: &RcFailsafeConfig,
    throttle_us: f64,
    roll_us: f64,
    pitch_us: f64,
    yaw_us: f64,
    dt_since_last_sec: f64,
) -> Result<RcFailsafeOutput, &'static str> {
    validate_config(cfg)?;
    if !throttle_us.is_finite()
        || !roll_us.is_finite()
        || !pitch_us.is_finite()
        || !yaw_us.is_finite()
        || !dt_since_last_sec.is_finite()
        || dt_since_last_sec < 0.0
    {
        return Err("channel inputs and dt_since_last_sec must be finite and non-negative");
    }
    if dt_since_last_sec >= cfg.timeout_sec {
        return Ok(neutral_fallback("signal_timeout"));
    }
    if throttle_us < cfg.failsafe_throttle_us {
        return Ok(neutral_fallback("throttle_failsafe"));
    }
    Ok(RcFailsafeOutput {
        in_failsafe: false,
        reason: None,
        throttle_norm: normalize_pwm(throttle_us, cfg),
        roll_norm: normalize_pwm(roll_us, cfg),
        pitch_norm: normalize_pwm(pitch_us, cfg),
        yaw_norm: normalize_pwm(yaw_us, cfg),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_invalid_config_and_non_finite_inputs() {
        let mut cfg = RcFailsafeConfig {
            pwm_min_us: 2000.0,
            pwm_max_us: 1000.0,
            ..Default::default()
        };
        assert!(validate_config(&cfg).is_err());
        cfg.pwm_min_us = 1000.0;
        cfg.timeout_sec = 0.0;
        assert!(validate_config(&cfg).is_err());
        assert!(evaluate_rc_failsafe(
            &RcFailsafeConfig::default(),
            f64::NAN,
            1500.0,
            1500.0,
            1500.0,
            0.1
        )
        .is_err());
    }

    #[test]
    fn triggers_throttle_failsafe_and_signal_timeout() {
        let cfg = RcFailsafeConfig::default();
        let low = evaluate_rc_failsafe(&cfg, 900.0, 1800.0, 1200.0, 1600.0, 0.1).unwrap();
        assert!(low.in_failsafe);
        assert_eq!(low.reason, Some("throttle_failsafe"));
        assert_eq!(
            (
                low.throttle_norm,
                low.roll_norm,
                low.pitch_norm,
                low.yaw_norm
            ),
            (-1.0, 0.0, 0.0, 0.0)
        );

        let timeout = evaluate_rc_failsafe(&cfg, 1500.0, 1800.0, 1200.0, 1600.0, 1.0).unwrap();
        assert!(timeout.in_failsafe);
        assert_eq!(timeout.reason, Some("signal_timeout"));
    }

    #[test]
    fn normalizes_valid_channels_into_unit_range() {
        let cfg = RcFailsafeConfig::default();
        let out = evaluate_rc_failsafe(&cfg, 1500.0, 2000.0, 1000.0, 1500.0, 0.05).unwrap();
        assert!(!out.in_failsafe);
        assert_eq!(out.reason, None);
        assert!((out.throttle_norm - 0.0).abs() < 1e-9);
        assert!((out.roll_norm - 1.0).abs() < 1e-9);
        assert!((out.pitch_norm + 1.0).abs() < 1e-9);
    }
}
