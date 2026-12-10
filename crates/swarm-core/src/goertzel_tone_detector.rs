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

/// Evaluates single-bin Goertzel DFT power and magnitude for `samples`.
pub fn detect_goertzel_tone(
    samples: &[f64],
    cfg: &GoertzelConfig,
) -> Result<GoertzelResult, GoertzelError> {
    validate_config(cfg)?;
    validate_samples(samples)?;

    let omega = 2.0 * std::f64::consts::PI * cfg.target_freq_hz / cfg.sample_rate_hz;
    let coeff = 2.0 * omega.cos();
    let mut s_prev = 0.0_f64;
    let mut s_prev2 = 0.0_f64;

    for &x in samples {
        let s = x + coeff * s_prev - s_prev2;
        s_prev2 = s_prev;
        s_prev = s;
    }

    let power = (s_prev * s_prev + s_prev2 * s_prev2 - coeff * s_prev * s_prev2).max(0.0);
    let magnitude = power.sqrt();
    let normalized_magnitude = (2.0 * magnitude) / (samples.len() as f64);

    Ok(GoertzelResult {
        power,
        magnitude,
        normalized_magnitude,
    })
}
