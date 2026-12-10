//! Sliding-window Hampel median and MAD outlier detector for UAV telemetry.

use std::collections::VecDeque;

/// Scale factor converting MAD to a Gaussian-consistent standard deviation.
pub const MAD_SCALE_FACTOR: f64 = 1.4826;

/// Configuration for the sliding-window Hampel outlier filter.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HampelConfig {
    pub window_size: usize,
    pub n_sigma: f64,
}

/// Errors returned by [`HampelFilter`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum HampelError {
    InvalidWindowSize,
    InvalidNSigma,
    NonFiniteSample,
}

/// Result of filtering a single telemetry sample.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HampelOutput {
    pub value: f64,
    pub is_outlier: bool,
    pub median: f64,
    pub mad_sigma: f64,
}

/// Sliding-window Hampel filter using median and scaled MAD.
#[derive(Debug, Clone)]
pub struct HampelFilter {
    config: HampelConfig,
    window: VecDeque<f64>,
}

impl HampelFilter {
    /// Create a new [`HampelFilter`] after validating configuration bounds.
    pub fn new(config: HampelConfig) -> Result<Self, HampelError> {
        if config.window_size < 3 || config.window_size % 2 == 0 {
            return Err(HampelError::InvalidWindowSize);
        }
        if !config.n_sigma.is_finite() || config.n_sigma <= 0.0 {
            return Err(HampelError::InvalidNSigma);
        }
        Ok(Self {
            config,
            window: VecDeque::with_capacity(config.window_size),
        })
    }

    /// Clear all buffered samples.
    pub fn reset(&mut self) {
        self.window.clear();
    }

    /// Push a telemetry sample and return the Hampel-filtered output.
    pub fn update(&mut self, sample: f64) -> Result<HampelOutput, HampelError> {
        if !sample.is_finite() {
            return Err(HampelError::NonFiniteSample);
        }
        if self.window.len() == self.config.window_size {
            self.window.pop_front();
        }
        self.window.push_back(sample);

        let mut sorted: Vec<f64> = self.window.iter().copied().collect();
        let median = median_of(&mut sorted);
        let mut deviations: Vec<f64> = sorted.iter().map(|&x| (x - median).abs()).collect();
        let mad_sigma = MAD_SCALE_FACTOR * median_of(&mut deviations);

        let threshold = self.config.n_sigma * mad_sigma;
        let is_outlier = if self.window.len() < 3 {
            false
        } else if mad_sigma == 0.0 {
            (sample - median).abs() > 0.0
        } else {
            (sample - median).abs() > threshold
        };

        Ok(HampelOutput {
            value: if is_outlier { median } else { sample },
            is_outlier,
            median,
            mad_sigma,
        })
    }
}

fn median_of(values: &mut [f64]) -> f64 {
    values.sort_by(|a, b| a.total_cmp(b));
    let mid = values.len() / 2;
    if values.len() % 2 == 1 {
        values[mid]
    } else {
        0.5 * (values[mid - 1] + values[mid])
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_invalid_config_and_non_finite_samples() {
        assert_eq!(
            HampelFilter::new(HampelConfig {
                window_size: 4,
                n_sigma: 3.0
            })
            .unwrap_err(),
            HampelError::InvalidWindowSize
        );
        assert_eq!(
            HampelFilter::new(HampelConfig {
                window_size: 5,
                n_sigma: 0.0
            })
            .unwrap_err(),
            HampelError::InvalidNSigma
        );
        let mut flt = HampelFilter::new(HampelConfig {
            window_size: 5,
            n_sigma: 3.0,
        })
        .unwrap();
        assert_eq!(
            flt.update(f64::NAN).unwrap_err(),
            HampelError::NonFiniteSample
        );
        assert_eq!(
            flt.update(f64::INFINITY).unwrap_err(),
            HampelError::NonFiniteSample
        );
    }

    #[test]
    fn replaces_spike_and_preserves_normal_telemetry() {
        let mut flt = HampelFilter::new(HampelConfig {
            window_size: 5,
            n_sigma: 3.0,
        })
        .unwrap();
        for s in [10.0, 10.2, 9.9, 10.1, 10.0] {
            let out = flt.update(s).unwrap();
            assert!(!out.is_outlier);
            assert_eq!(out.value, s);
        }
        let spike = flt.update(95.0).unwrap();
        assert!(spike.is_outlier);
        assert!((spike.value - spike.median).abs() < 1e-12);
    }

    #[test]
    fn handles_flatline_zero_mad_and_reset() {
        let mut flt = HampelFilter::new(HampelConfig {
            window_size: 3,
            n_sigma: 3.0,
        })
        .unwrap();
        for _ in 0..3 {
            assert!(!flt.update(5.0).unwrap().is_outlier);
        }
        let spike = flt.update(6.5).unwrap();
        assert!(spike.is_outlier);
        assert_eq!(spike.value, 5.0);
        flt.reset();
        assert!(!flt.update(6.5).unwrap().is_outlier);
    }
}
