//! In-place iterative Cooley-Tukey radix-2 FFT and rotor vibration peak detector.

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Complex {
    pub re: f64,
    pub im: f64,
}

impl Complex {
    pub const fn new(re: f64, im: f64) -> Self {
        Self { re, im }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FftError {
    EmptyInput,
    NotPowerOfTwo,
    NonFiniteInput,
    InvalidSampleRate,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PeakFrequency {
    pub bin_index: usize,
    pub frequency_hz: f64,
    pub magnitude: f64,
}

pub fn validate_fft_input(buf: &[Complex]) -> Result<(), FftError> {
    if buf.is_empty() {
        return Err(FftError::EmptyInput);
    }
    if !buf.len().is_power_of_two() {
        return Err(FftError::NotPowerOfTwo);
    }
    if buf.iter().any(|c| !c.re.is_finite() || !c.im.is_finite()) {
        return Err(FftError::NonFiniteInput);
    }
    Ok(())
}

pub fn validate_sample_rate(sample_rate_hz: f64) -> Result<(), FftError> {
    if !sample_rate_hz.is_finite() || sample_rate_hz <= 0.0 {
        return Err(FftError::InvalidSampleRate);
    }
    Ok(())
}
