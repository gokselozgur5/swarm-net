//! Hamming-windowed sinc linear-phase FIR low-pass filter.

/// Errors returned by FIR filter configuration and processing.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum FirFilterError {
    /// Sample rate must be finite and strictly positive.
    InvalidSampleRate,
    /// Cutoff frequency must be finite, strictly positive, and below Nyquist.
    InvalidCutoffFrequency,
    /// Tap count must be an odd integer >= 3.
    InvalidTapCount,
    /// Input sample must be finite.
    NonFiniteSample,
}

/// Configuration for a Hamming-windowed sinc low-pass FIR filter.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FirFilterConfig {
    pub sample_rate_hz: f64,
    pub cutoff_hz: f64,
    pub num_taps: usize,
}

impl FirFilterConfig {
    /// Validate filter parameters against Nyquist and odd-tap constraints.
    pub fn validate(&self) -> Result<(), FirFilterError> {
        if !self.sample_rate_hz.is_finite() || self.sample_rate_hz <= 0.0 {
            return Err(FirFilterError::InvalidSampleRate);
        }
        let nyquist = 0.5 * self.sample_rate_hz;
        if !self.cutoff_hz.is_finite() || self.cutoff_hz <= 0.0 || self.cutoff_hz >= nyquist {
            return Err(FirFilterError::InvalidCutoffFrequency);
        }
        if self.num_taps < 3 || self.num_taps % 2 == 0 {
            return Err(FirFilterError::InvalidTapCount);
        }
        Ok(())
    }
}
