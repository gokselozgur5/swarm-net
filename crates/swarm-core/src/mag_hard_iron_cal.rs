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

/// Computes hard-iron offset, axis-span scale factors, and sphericity score.
pub fn calibrate_magnetometer(
    samples: &[[f64; 3]],
    cfg: &MagCalConfig,
) -> Result<MagCalResult, MagCalError> {
    let (mins, maxs) = validate_samples(samples, cfg)?;
    let mut offset = [0.0; 3];
    let mut half_spans = [0.0; 3];
    for i in 0..3 {
        offset[i] = 0.5 * (maxs[i] + mins[i]);
        half_spans[i] = 0.5 * (maxs[i] - mins[i]);
    }
    let avg_half_span = (half_spans[0] + half_spans[1] + half_spans[2]) / 3.0;
    let scale = [
        avg_half_span / half_spans[0],
        avg_half_span / half_spans[1],
        avg_half_span / half_spans[2],
    ];
    let min_hs = half_spans[0].min(half_spans[1]).min(half_spans[2]);
    let max_hs = half_spans[0].max(half_spans[1]).max(half_spans[2]);
    let sphericity = (min_hs / max_hs).clamp(0.0, 1.0);
    Ok(MagCalResult {
        offset,
        scale,
        sphericity,
    })
}

/// Applies hard-iron offset removal and axis-scale correction to a 3-axis sample.
pub fn apply_mag_calibration(sample: [f64; 3], cal: &MagCalResult) -> [f64; 3] {
    [
        (sample[0] - cal.offset[0]) * cal.scale[0],
        (sample[1] - cal.offset[1]) * cal.scale[1],
        (sample[2] - cal.offset[2]) * cal.scale[2],
    ]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_invalid_inputs() {
        let cfg = MagCalConfig::default();
        assert_eq!(
            calibrate_magnetometer(&[], &cfg),
            Err(MagCalError::EmptySamples)
        );
        assert_eq!(
            calibrate_magnetometer(&[[f64::NAN, 0.0, 0.0]], &cfg),
            Err(MagCalError::NonFiniteSample)
        );
        assert_eq!(
            calibrate_magnetometer(&[[1.0, 1.0, 1.0], [2.0, 2.0, 1.0]], &cfg),
            Err(MagCalError::DegenerateAxisSpan)
        );
        let bad_cfg = MagCalConfig { min_span: 0.0 };
        assert_eq!(
            calibrate_magnetometer(&[[0.0, 0.0, 0.0], [1.0, 1.0, 1.0]], &bad_cfg),
            Err(MagCalError::InvalidMinSpan)
        );
    }

    #[test]
    fn calibrates_offset_scale_and_sphericity() {
        let samples = [
            [-8.0, 4.0, -2.0],
            [12.0, 4.0, -2.0],
            [2.0, -1.0, -2.0],
            [2.0, 9.0, -2.0],
            [2.0, 4.0, -7.0],
            [2.0, 4.0, 3.0],
        ];
        let res = calibrate_magnetometer(&samples, &MagCalConfig::default()).unwrap();
        assert_eq!(res.offset, [2.0, 4.0, -2.0]);
        assert!((res.sphericity - 0.5).abs() < 1e-12);
        let corrected = apply_mag_calibration([12.0, 9.0, 3.0], &res);
        for v in corrected {
            assert!((v - 20.0 / 3.0).abs() < 1e-12);
        }
    }
}
