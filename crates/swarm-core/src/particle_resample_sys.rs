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

/// Normalize weights, compute ESS, and draw systematic particle indices.
pub fn systematic_resample(weights: &[f64], offset: f64) -> Result<ResampleResult, ResampleError> {
    if !offset.is_finite() || !(0.0..1.0).contains(&offset) {
        return Err(ResampleError::InvalidOffset);
    }
    let sum = validate_weights(weights)?;
    let n = weights.len();
    let inv_sum = 1.0 / sum;
    let mut normalized = Vec::with_capacity(n);
    let mut sum_sq = 0.0;
    for &w in weights {
        let nw = w * inv_sum;
        sum_sq += nw * nw;
        normalized.push(nw);
    }
    let ess = 1.0 / sum_sq;
    let step = 1.0 / (n as f64);
    let mut indices = Vec::with_capacity(n);
    let mut cumsum = normalized[0];
    let mut i = 0;
    for k in 0..n {
        let u = (k as f64 + offset) * step;
        while u > cumsum && i + 1 < n {
            i += 1;
            cumsum += normalized[i];
        }
        indices.push(i);
    }
    Ok(ResampleResult {
        indices,
        normalized_weights: normalized,
        ess,
    })
}
