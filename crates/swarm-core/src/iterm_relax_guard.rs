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
            return Err(ItermRelaxError::InvalidParameter("cutoff_hz must be finite and > 0"));
        }
        if !threshold_dps.is_finite() || threshold_dps <= 0.0 {
            return Err(ItermRelaxError::InvalidParameter(
                "threshold_dps must be finite and > 0",
            ));
        }
        Ok(Self { cutoff_hz, threshold_dps })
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
        Self { config, lpf_setpoint: 0.0, initialized: false }
    }

    /// Reset internal low-pass filter state.
    pub fn reset(&mut self) {
        self.lpf_setpoint = 0.0;
        self.initialized = false;
    }

    pub(crate) fn pi() -> f64 {
        PI
    }
}
