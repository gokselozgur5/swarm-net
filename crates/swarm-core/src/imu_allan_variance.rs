//! Overlapping Allan variance and deviation analyzer for IMU noise.

#[derive(Debug, Clone, PartialEq)]
pub struct AllanVarianceResult {
    pub cluster_sizes: Vec<usize>,
    pub taus_s: Vec<f64>,
    pub allan_variances: Vec<f64>,
    pub allan_deviations: Vec<f64>,
}

#[derive(Debug, Clone, PartialEq)]
pub enum AllanVarianceError {
    InvalidSampleRate(f64),
    InsufficientSamples(usize),
    NonFiniteSample { index: usize, value: f64 },
}

pub fn validate_imu_samples(samples: &[f64], sample_rate_hz: f64) -> Result<(), AllanVarianceError> {
    if !sample_rate_hz.is_finite() || sample_rate_hz <= 0.0 {
        return Err(AllanVarianceError::InvalidSampleRate(sample_rate_hz));
    }
    if samples.len() < 3 {
        return Err(AllanVarianceError::InsufficientSamples(samples.len()));
    }
    for (index, &value) in samples.iter().enumerate() {
        if !value.is_finite() {
            return Err(AllanVarianceError::NonFiniteSample { index, value });
        }
    }
    Ok(())
}
