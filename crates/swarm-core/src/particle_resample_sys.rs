/// Errors returned by systematic particle resampling.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ResampleError {
    EmptyWeights,
    InvalidWeight,
    ZeroWeightSum,
    InvalidOffset,
}

/// Output of systematic resampling and ESS evaluation.
#[derive(Debug, Clone, PartialEq)]
pub struct ResampleResult {
    pub indices: Vec<usize>,
    pub normalized_weights: Vec<f64>,
    pub ess: f64,
}

/// Validate particle weights and return their positive finite sum.
pub fn validate_weights(weights: &[f64]) -> Result<f64, ResampleError> {
    if weights.is_empty() {
        return Err(ResampleError::EmptyWeights);
    }
    let mut sum = 0.0;
    for &w in weights {
        if !w.is_finite() || w < 0.0 {
            return Err(ResampleError::InvalidWeight);
        }
        sum += w;
    }
    if sum <= 0.0 || !sum.is_finite() {
        return Err(ResampleError::ZeroWeightSum);
    }
    Ok(sum)
}
