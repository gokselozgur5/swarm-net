//! RC stick deadband, cubic expo, and super-rate angular-velocity setpoint mapper.

/// Validation errors for RC rate configuration and stick inputs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RcRateError {
    /// Input or configuration value is NaN or infinite.
    NonFiniteInput,
    /// Deadband must lie in `[0.0, 1.0)`.
    InvalidDeadband,
    /// Expo factor must lie in `[0.0, 1.0]`.
    InvalidExpo,
    /// Base rate must be non-negative and super-rate must lie in `[0.0, 1.0)`.
    InvalidRate,
}

/// Configuration for Betaflight/Actual-style RC stick-to-rate mapping.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RcRateConfig {
    /// Base angular velocity at full deflection before super-rate (deg/s).
    pub rc_rate_deg_s: f64,
    /// Cubic expo factor in `[0.0, 1.0]`.
    pub expo: f64,
    /// Super-rate factor in `[0.0, 1.0)` amplifying high-deflection rates.
    pub super_rate: f64,
    /// Symmetric stick deadband in `[0.0, 1.0)`.
    pub deadband: f64,
}

impl RcRateConfig {
    /// Validate configuration bounds and finiteness.
    pub fn validate(&self) -> Result<(), RcRateError> {
        if !self.rc_rate_deg_s.is_finite()
            || !self.expo.is_finite()
            || !self.super_rate.is_finite()
            || !self.deadband.is_finite()
        {
            return Err(RcRateError::NonFiniteInput);
        }
        if !(0.0..1.0).contains(&self.deadband) {
            return Err(RcRateError::InvalidDeadband);
        }
        if !(0.0..=1.0).contains(&self.expo) {
            return Err(RcRateError::InvalidExpo);
        }
        if self.rc_rate_deg_s < 0.0 || !(0.0..1.0).contains(&self.super_rate) {
            return Err(RcRateError::InvalidRate);
        }
        Ok(())
    }
}

/// Map a normalized RC stick command (`[-1.0, 1.0]`) to angular velocity in deg/s.
pub fn apply_rc_rates(stick: f64, cfg: &RcRateConfig) -> Result<f64, RcRateError> {
    if !stick.is_finite() {
        return Err(RcRateError::NonFiniteInput);
    }
    cfg.validate()?;
    let clamped = stick.clamp(-1.0, 1.0);
    let abs_stick = clamped.abs();
    if abs_stick <= cfg.deadband {
        return Ok(0.0);
    }
    let rescaled = (abs_stick - cfg.deadband) / (1.0 - cfg.deadband);
    let expo_curve = rescaled * (1.0 - cfg.expo) + rescaled.powi(3) * cfg.expo;
    let super_factor = 1.0 / (1.0 - cfg.super_rate * rescaled);
    Ok(clamped.signum() * cfg.rc_rate_deg_s * expo_curve * super_factor)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn default_cfg() -> RcRateConfig {
        RcRateConfig {
            rc_rate_deg_s: 200.0,
            expo: 0.4,
            super_rate: 0.7,
            deadband: 0.05,
        }
    }

    #[test]
    fn deadband_zeroes_and_rescales_smoothly() {
        let cfg = default_cfg();
        assert_eq!(apply_rc_rates(0.04, &cfg).unwrap(), 0.0);
        assert_eq!(apply_rc_rates(-0.05, &cfg).unwrap(), 0.0);
        let just_outside = apply_rc_rates(0.06, &cfg).unwrap();
        assert!(just_outside > 0.0 && just_outside < 5.0);
    }

    #[test]
    fn symmetric_cubic_expo_and_super_rate_at_full_deflection() {
        let cfg = default_cfg();
        let pos = apply_rc_rates(1.0, &cfg).unwrap();
        let neg = apply_rc_rates(-1.0, &cfg).unwrap();
        let expected = 200.0 / (1.0 - 0.7);
        assert!((pos - expected).abs() < 1e-6);
        assert!((neg + expected).abs() < 1e-6);
        assert_eq!(apply_rc_rates(1.5, &cfg).unwrap(), pos);
    }

    #[test]
    fn rejects_non_finite_and_invalid_config() {
        let cfg = default_cfg();
        assert_eq!(
            apply_rc_rates(f64::NAN, &cfg),
            Err(RcRateError::NonFiniteInput)
        );
        assert_eq!(
            apply_rc_rates(f64::INFINITY, &cfg),
            Err(RcRateError::NonFiniteInput)
        );
        assert_eq!(
            apply_rc_rates(
                0.5,
                &RcRateConfig {
                    deadband: 1.0,
                    ..cfg
                }
            ),
            Err(RcRateError::InvalidDeadband)
        );
        assert_eq!(
            apply_rc_rates(0.5, &RcRateConfig { expo: -0.1, ..cfg }),
            Err(RcRateError::InvalidExpo)
        );
        assert_eq!(
            apply_rc_rates(
                0.5,
                &RcRateConfig {
                    super_rate: 1.0,
                    ..cfg
                }
            ),
            Err(RcRateError::InvalidRate)
        );
    }
}
