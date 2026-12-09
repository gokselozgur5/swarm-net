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

pub fn validate_imu_samples(
    samples: &[f64],
    sample_rate_hz: f64,
) -> Result<(), AllanVarianceError> {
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

/// Computes overlapping Allan variance and deviation across cluster sizes.
pub fn compute_overlapping_allan_variance(
    samples: &[f64],
    sample_rate_hz: f64,
    cluster_sizes: Option<&[usize]>,
) -> Result<AllanVarianceResult, AllanVarianceError> {
    validate_imu_samples(samples, sample_rate_hz)?;
    let n = samples.len();
    let max_m = (n - 1) / 2;
    let mut prefix = Vec::with_capacity(n + 1);
    prefix.push(0.0);
    for &s in samples {
        prefix.push(prefix.last().unwrap() + s);
    }
    let m_list: Vec<usize> = match cluster_sizes {
        Some(sizes) => sizes
            .iter()
            .copied()
            .filter(|&m| m >= 1 && m <= max_m)
            .collect(),
        None => {
            let mut out = Vec::new();
            let mut m = 1usize;
            while m <= max_m {
                out.push(m);
                m = (m * 2).max(m + 1);
            }
            out
        }
    };
    let mut taus_s = Vec::with_capacity(m_list.len());
    let mut allan_variances = Vec::with_capacity(m_list.len());
    let mut allan_deviations = Vec::with_capacity(m_list.len());
    for &m in &m_list {
        let count = n - 2 * m;
        let mf = m as f64;
        let mut sum_sq = 0.0;
        for i in 0..count {
            let y1 = (prefix[i + m] - prefix[i]) / mf;
            let y2 = (prefix[i + 2 * m] - prefix[i + m]) / mf;
            let diff = y2 - y1;
            sum_sq += diff * diff;
        }
        let avar = sum_sq / (2.0 * count as f64);
        taus_s.push(mf / sample_rate_hz);
        allan_variances.push(avar);
        allan_deviations.push(avar.sqrt());
    }
    Ok(AllanVarianceResult {
        cluster_sizes: m_list,
        taus_s,
        allan_variances,
        allan_deviations,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_invalid_inputs() {
        assert_eq!(
            validate_imu_samples(&[0.0, 0.0, 0.0], 0.0),
            Err(AllanVarianceError::InvalidSampleRate(0.0))
        );
        assert_eq!(
            validate_imu_samples(&[0.0, 0.0], 100.0),
            Err(AllanVarianceError::InsufficientSamples(2))
        );
        assert!(matches!(
            validate_imu_samples(&[0.0, f64::NAN, 0.0], 100.0),
            Err(AllanVarianceError::NonFiniteSample { index: 1, .. })
        ));
    }

    #[test]
    fn constant_signal_has_zero_allan_variance() {
        let samples = vec![1.5; 32];
        let res = compute_overlapping_allan_variance(&samples, 100.0, None).unwrap();
        assert_eq!(res.cluster_sizes, vec![1, 2, 4, 8]);
        assert!(res.allan_variances.iter().all(|&v| v == 0.0));
        assert!(res.allan_deviations.iter().all(|&d| d == 0.0));
    }

    #[test]
    fn alternating_signal_matches_exact_avar() {
        let samples = vec![1.0, -1.0, 1.0, -1.0, 1.0];
        let res = compute_overlapping_allan_variance(&samples, 10.0, Some(&[1])).unwrap();
        assert_eq!(res.taus_s, vec![0.1]);
        assert!((res.allan_variances[0] - 2.0).abs() < 1e-12);
        assert!((res.allan_deviations[0] - 2.0_f64.sqrt()).abs() < 1e-12);
    }
}
