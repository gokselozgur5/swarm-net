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
