//! Second-order maximally-flat Butterworth low-pass biquad IIR filter.

/// Validation errors for [`ButterworthBiquad`] construction.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ButterworthError {
    /// Sample rate must be finite and strictly positive.
    InvalidSampleRate,
    /// Cutoff frequency must be finite and strictly positive.
    InvalidCutoff,
    /// Cutoff frequency must be strictly below the Nyquist frequency.
    CutoffAboveNyquist,
}

/// Second-order Butterworth low-pass biquad filter (Direct Form II Transposed).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ButterworthBiquad {
    b0: f64,
    b1: f64,
    b2: f64,
    a1: f64,
    a2: f64,
    z1: f64,
    z2: f64,
}

impl ButterworthBiquad {
    /// Validates filter parameters against finite, positive, and Nyquist bounds.
    pub fn validate_params(sample_rate_hz: f64, cutoff_hz: f64) -> Result<(), ButterworthError> {
        if !sample_rate_hz.is_finite() || sample_rate_hz <= 0.0 {
            return Err(ButterworthError::InvalidSampleRate);
        }
        if !cutoff_hz.is_finite() || cutoff_hz <= 0.0 {
            return Err(ButterworthError::InvalidCutoff);
        }
        if cutoff_hz >= 0.5 * sample_rate_hz {
            return Err(ButterworthError::CutoffAboveNyquist);
        }
        Ok(())
    }
}
