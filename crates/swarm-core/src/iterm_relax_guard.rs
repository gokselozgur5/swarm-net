//! High-pass setpoint-rate PID I-term relax attenuator.

use std::f64::consts::PI;
use std::fmt;

/// Error returned by [`ItermRelaxConfig`] or [`ItermRelaxGuard`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ItermRelaxError {
    InvalidParameter(&'static str),
}

impl fmt::Display for ItermRelaxError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidParameter(msg) => write!(f, "invalid i-term relax parameter: {msg}"),
        }
    }
}

impl std::error::Error for ItermRelaxError {}

/// Configuration for [`ItermRelaxGuard`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ItermRelaxConfig {
    pub cutoff_hz: f64,
    pub threshold_dps: f64,
}

impl ItermRelaxConfig {
    /// Validate and construct a new [`ItermRelaxConfig`].
    pub fn new(cutoff_hz: f64, threshold_dps: f64) -> Result<Self, ItermRelaxError> {
        if !cutoff_hz.is_finite() || cutoff_hz <= 0.0 {
            return Err(ItermRelaxError::InvalidParameter(
                "cutoff_hz must be finite and > 0",
            ));
        }
        if !threshold_dps.is_finite() || threshold_dps <= 0.0 {
            return Err(ItermRelaxError::InvalidParameter(
                "threshold_dps must be finite and > 0",
            ));
        }
        Ok(Self {
            cutoff_hz,
            threshold_dps,
        })
    }
}

/// Attenuates PID integral error during rapid setpoint changes.
#[derive(Debug, Clone)]
pub struct ItermRelaxGuard {
    pub(crate) config: ItermRelaxConfig,
    pub(crate) lpf_setpoint: f64,
    pub(crate) initialized: bool,
}

impl ItermRelaxGuard {
    /// Create a new [`ItermRelaxGuard`] from validated configuration.
    pub fn new(config: ItermRelaxConfig) -> Self {
        Self {
            config,
            lpf_setpoint: 0.0,
            initialized: false,
        }
    }

    /// Reset internal low-pass filter state.
    pub fn reset(&mut self) {
        self.lpf_setpoint = 0.0;
        self.initialized = false;
    }

    pub(crate) fn pi() -> f64 {
        PI
    }

    /// Compute relaxed integral error from current setpoint rate, PID error, and timestep.
    pub fn update(
        &mut self,
        setpoint_dps: f64,
        error: f64,
        dt_s: f64,
    ) -> Result<f64, ItermRelaxError> {
        if !setpoint_dps.is_finite() {
            return Err(ItermRelaxError::InvalidParameter(
                "setpoint_dps must be finite",
            ));
        }
        if !error.is_finite() {
            return Err(ItermRelaxError::InvalidParameter("error must be finite"));
        }
        if !dt_s.is_finite() || dt_s <= 0.0 {
            return Err(ItermRelaxError::InvalidParameter(
                "dt_s must be finite and > 0",
            ));
        }
        if !self.initialized {
            self.lpf_setpoint = setpoint_dps;
            self.initialized = true;
            return Ok(error);
        }
        let rc_term = 2.0 * Self::pi() * self.config.cutoff_hz * dt_s;
        let alpha = rc_term / (1.0 + rc_term);
        self.lpf_setpoint += alpha * (setpoint_dps - self.lpf_setpoint);
        let setpoint_hp = (setpoint_dps - self.lpf_setpoint).abs();
        let relax_factor = (1.0 - setpoint_hp / self.config.threshold_dps).clamp(0.0, 1.0);
        Ok(error * relax_factor)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_invalid_config_and_inputs() {
        assert!(ItermRelaxConfig::new(0.0, 40.0).is_err());
        assert!(ItermRelaxConfig::new(15.0, -5.0).is_err());
        assert!(ItermRelaxConfig::new(f64::NAN, 40.0).is_err());
        assert!(ItermRelaxConfig::new(15.0, f64::INFINITY).is_err());
        let cfg = ItermRelaxConfig::new(15.0, 40.0).unwrap();
        let mut guard = ItermRelaxGuard::new(cfg);
        assert!(guard.update(f64::NAN, 1.0, 0.01).is_err());
        assert!(guard.update(0.0, f64::INFINITY, 0.01).is_err());
        assert!(guard.update(0.0, 1.0, 0.0).is_err());
    }

    #[test]
    fn steady_state_passes_error_through() {
        let cfg = ItermRelaxConfig::new(15.0, 40.0).unwrap();
        let mut guard = ItermRelaxGuard::new(cfg);
        let first = guard.update(10.0, 5.0, 0.002).unwrap();
        let second = guard.update(10.0, 5.0, 0.002).unwrap();
        assert!((first - 5.0).abs() < 1e-12);
        assert!((second - 5.0).abs() < 1e-12);
    }

    #[test]
    fn rapid_flip_attenuates_and_recovers_after_reset() {
        let cfg = ItermRelaxConfig::new(10.0, 30.0).unwrap();
        let mut guard = ItermRelaxGuard::new(cfg);
        let _ = guard.update(0.0, 10.0, 0.001).unwrap();
        let attenuated = guard.update(500.0, 10.0, 0.001).unwrap();
        assert!(attenuated.abs() < 1e-12);
        guard.reset();
        let after_reset = guard.update(500.0, 10.0, 0.001).unwrap();
        assert!((after_reset - 10.0).abs() < 1e-12);
    }
}
