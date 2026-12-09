//! 2nd-order Direct Form II transposed biquad notch filter for IMU gyro noise.

use std::f64::consts::PI;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NotchError {
    InvalidSampleRate,
    InvalidCenterFrequency,
    InvalidQFactor,
    InvalidInput,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BiquadNotchConfig {
    pub sample_rate_hz: f64,
    pub center_freq_hz: f64,
    pub q_factor: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BiquadNotchFilter {
    sample_rate_hz: f64,
    center_freq_hz: f64,
    q_factor: f64,
    b0: f64,
    b1: f64,
    b2: f64,
    a1: f64,
    a2: f64,
    z1: f64,
    z2: f64,
}

pub(crate) fn validate_params(
    sample_rate_hz: f64,
    center_freq_hz: f64,
    q_factor: f64,
) -> Result<(), NotchError> {
    if !sample_rate_hz.is_finite() || sample_rate_hz <= 0.0 {
        return Err(NotchError::InvalidSampleRate);
    }
    if !center_freq_hz.is_finite()
        || center_freq_hz <= 0.0
        || center_freq_hz >= 0.5 * sample_rate_hz
    {
        return Err(NotchError::InvalidCenterFrequency);
    }
    if !q_factor.is_finite() || q_factor <= 0.0 {
        return Err(NotchError::InvalidQFactor);
    }
    Ok(())
}
