//! Single-bin Goertzel DFT tone detector for rotor-RPM harmonic monitoring.

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GoertzelConfig {
    pub sample_rate_hz: f64,
    pub target_freq_hz: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GoertzelResult {
    pub power: f64,
    pub magnitude: f64,
    pub normalized_magnitude: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GoertzelError {
    InvalidSampleRate,
    FrequencyOutOfRange,
    EmptyBlock,
    NonFiniteSample,
}

pub fn validate_config(cfg: &GoertzelConfig) -> Result<(), GoertzelError> {
    if !cfg.sample_rate_hz.is_finite() || cfg.sample_rate_hz <= 0.0 {
        return Err(GoertzelError::InvalidSampleRate);
    }
    let nyquist = cfg.sample_rate_hz * 0.5;
    if !cfg.target_freq_hz.is_finite() || cfg.target_freq_hz < 0.0 || cfg.target_freq_hz > nyquist
    {
        return Err(GoertzelError::FrequencyOutOfRange);
    }
    Ok(())
}

pub fn validate_samples(samples: &[f64]) -> Result<(), GoertzelError> {
    if samples.is_empty() {
        return Err(GoertzelError::EmptyBlock);
    }
    if samples.iter().any(|s| !s.is_finite()) {
        return Err(GoertzelError::NonFiniteSample);
    }
    Ok(())
}
