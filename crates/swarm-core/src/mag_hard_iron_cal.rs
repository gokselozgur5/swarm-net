//! 3-axis magnetometer hard-iron offset and axis-span scale calibrator.

/// Errors returned by magnetometer hard-iron calibration.
#[derive(Debug, Clone, PartialEq)]
pub enum MagCalError {
    EmptySamples,
    NonFiniteSample,
    InvalidMinSpan,
    DegenerateAxisSpan,
}

/// Configuration for magnetometer calibration.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MagCalConfig {
    pub min_span: f64,
}

impl Default for MagCalConfig {
    fn default() -> Self {
        Self { min_span: 1e-6 }
    }
}

/// Calibration output: hard-iron offset, axis-scale factors, and sphericity score.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MagCalResult {
    pub offset: [f64; 3],
    pub scale: [f64; 3],
    pub sphericity: f64,
}

/// Validates input samples and config, returning per-axis `(min, max)` bounds.
pub fn validate_samples(
    samples: &[[f64; 3]],
    cfg: &MagCalConfig,
) -> Result<([f64; 3], [f64; 3]), MagCalError> {
    if !cfg.min_span.is_finite() || cfg.min_span <= 0.0 {
        return Err(MagCalError::InvalidMinSpan);
    }
    if samples.is_empty() {
        return Err(MagCalError::EmptySamples);
    }
    let (mut mins, mut maxs) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
    for s in samples {
        for i in 0..3 {
            if !s[i].is_finite() {
                return Err(MagCalError::NonFiniteSample);
            }
            mins[i] = mins[i].min(s[i]);
            maxs[i] = maxs[i].max(s[i]);
        }
    }
    for i in 0..3 {
        if (maxs[i] - mins[i]) < cfg.min_span {
            return Err(MagCalError::DegenerateAxisSpan);
        }
    }
    Ok((mins, maxs))
}
