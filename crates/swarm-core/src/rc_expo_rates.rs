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
