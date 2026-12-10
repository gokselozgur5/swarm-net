//! Takeoff-field QFE barometric reference calibrator and AGL converter.

use core::fmt;

/// Errors returned by [`BaroQfeCalibrator`] operations.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BaroQfeError {
    InvalidPressure,
    InvalidTemperature,
    InvalidConfig,
    NotCalibrated,
}

impl fmt::Display for BaroQfeError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidPressure => f.write_str("pressure must be finite and positive"),
            Self::InvalidTemperature => f.write_str("temperature must be finite and above -273.15 C"),
            Self::InvalidConfig => f.write_str("config parameters must be finite"),
            Self::NotCalibrated => f.write_str("QFE reference pressure has not been calibrated"),
        }
    }
}

impl std::error::Error for BaroQfeError {}

/// Configuration for QFE reference calibration and thermal drift compensation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BaroQfeConfig {
    pub temp_drift_pa_per_c: f64,
    pub max_bias_shift_pa: f64,
}

impl Default for BaroQfeConfig {
    fn default() -> Self {
        Self { temp_drift_pa_per_c: 0.0, max_bias_shift_pa: 250.0 }
    }
}

pub(crate) fn validate_pressure_pa(p_pa: f64) -> Result<f64, BaroQfeError> {
    if !p_pa.is_finite() || p_pa <= 0.0 {
        return Err(BaroQfeError::InvalidPressure);
    }
    Ok(p_pa)
}

pub(crate) fn validate_temp_c(t_c: f64) -> Result<f64, BaroQfeError> {
    if !t_c.is_finite() || t_c <= -273.15 {
        return Err(BaroQfeError::InvalidTemperature);
    }
    Ok(t_c)
}
