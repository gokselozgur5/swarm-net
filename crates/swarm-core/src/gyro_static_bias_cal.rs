//! 3-axis stationary-motion gyroscope bias calibrator with motion guard.

use std::collections::VecDeque;

/// Configuration for [`GyroStaticBiasCal`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GyroBiasConfig {
    pub window_size: usize,
    pub max_variance: f64,
    pub min_samples: usize,
}

/// Validation errors for gyroscope bias calibration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GyroBiasError {
    InvalidConfig,
    NonFiniteSample,
}

/// Current calibration state after processing a sample.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GyroBiasStatus {
    Collecting,
    Converged,
    MotionDetected,
}

/// 3-axis stationary gyroscope bias estimator with variance-based motion reset.
#[derive(Debug, Clone)]
pub struct GyroStaticBiasCal {
    pub(crate) config: GyroBiasConfig,
    pub(crate) window: VecDeque<[f64; 3]>,
    pub(crate) sum: [f64; 3],
    pub(crate) count: usize,
    pub(crate) last_bias: Option<[f64; 3]>,
}

impl GyroStaticBiasCal {
    /// Creates a new calibrator after validating configuration bounds.
    pub fn new(config: GyroBiasConfig) -> Result<Self, GyroBiasError> {
        if config.window_size == 0
            || config.min_samples == 0
            || !config.max_variance.is_finite()
            || config.max_variance <= 0.0
        {
            return Err(GyroBiasError::InvalidConfig);
        }
        Ok(Self {
            config,
            window: VecDeque::with_capacity(config.window_size),
            sum: [0.0; 3],
            count: 0,
            last_bias: None,
        })
    }

    /// Clears accumulated samples and convergence state.
    pub fn reset(&mut self) {
        self.window.clear();
        self.sum = [0.0; 3];
        self.count = 0;
        self.last_bias = None;
    }

    /// Returns the latest converged 3-axis bias estimate, if available.
    pub fn bias(&self) -> Option<[f64; 3]> {
        self.last_bias
    }

    /// Processes one 3-axis gyroscope sample and updates bias or resets on motion.
    pub fn update(&mut self, sample: [f64; 3]) -> Result<GyroBiasStatus, GyroBiasError> {
        if sample.iter().any(|v| !v.is_finite()) {
            return Err(GyroBiasError::NonFiniteSample);
        }
        if self.window.len() == self.config.window_size {
            if let Some(old) = self.window.pop_front() {
                for i in 0..3 {
                    self.sum[i] -= old[i];
                }
            }
        }
        self.window.push_back(sample);
        for i in 0..3 {
            self.sum[i] += sample[i];
        }
        self.count += 1;

        let n = self.window.len() as f64;
        let mean = [self.sum[0] / n, self.sum[1] / n, self.sum[2] / n];
        if self.window.len() >= 2 {
            let mut var = [0.0; 3];
            for s in &self.window {
                for i in 0..3 {
                    let d = s[i] - mean[i];
                    var[i] += d * d;
                }
            }
            if var.iter().any(|v| (*v / n) > self.config.max_variance) {
                self.reset();
                return Ok(GyroBiasStatus::MotionDetected);
            }
        }
        if self.count >= self.config.min_samples {
            self.last_bias = Some(mean);
            return Ok(GyroBiasStatus::Converged);
        }
        Ok(GyroBiasStatus::Collecting)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cfg() -> GyroBiasConfig {
        GyroBiasConfig {
            window_size: 4,
            max_variance: 1e-4,
            min_samples: 3,
        }
    }

    #[test]
    fn rejects_invalid_config() {
        assert_eq!(
            GyroStaticBiasCal::new(GyroBiasConfig {
                window_size: 0,
                ..cfg()
            })
            .unwrap_err(),
            GyroBiasError::InvalidConfig
        );
        assert_eq!(
            GyroStaticBiasCal::new(GyroBiasConfig {
                min_samples: 0,
                ..cfg()
            })
            .unwrap_err(),
            GyroBiasError::InvalidConfig
        );
        assert_eq!(
            GyroStaticBiasCal::new(GyroBiasConfig {
                max_variance: 0.0,
                ..cfg()
            })
            .unwrap_err(),
            GyroBiasError::InvalidConfig
        );
        assert_eq!(
            GyroStaticBiasCal::new(GyroBiasConfig {
                max_variance: f64::NAN,
                ..cfg()
            })
            .unwrap_err(),
            GyroBiasError::InvalidConfig
        );
    }

    #[test]
    fn rejects_non_finite_sample() {
        let mut cal = GyroStaticBiasCal::new(cfg()).unwrap();
        assert_eq!(
            cal.update([f64::NAN, 0.0, 0.0]),
            Err(GyroBiasError::NonFiniteSample)
        );
        assert_eq!(
            cal.update([0.0, f64::INFINITY, 0.0]),
            Err(GyroBiasError::NonFiniteSample)
        );
    }

    #[test]
    fn converges_on_stationary_samples() {
        let mut cal = GyroStaticBiasCal::new(cfg()).unwrap();
        assert_eq!(
            cal.update([0.01, -0.02, 0.03]),
            Ok(GyroBiasStatus::Collecting)
        );
        assert_eq!(
            cal.update([0.01, -0.02, 0.03]),
            Ok(GyroBiasStatus::Collecting)
        );
        assert_eq!(
            cal.update([0.01, -0.02, 0.03]),
            Ok(GyroBiasStatus::Converged)
        );
        let b = cal.bias().unwrap();
        assert!(
            (b[0] - 0.01).abs() < 1e-9 && (b[1] + 0.02).abs() < 1e-9 && (b[2] - 0.03).abs() < 1e-9
        );
    }

    #[test]
    fn resets_on_motion_spike() {
        let mut cal = GyroStaticBiasCal::new(cfg()).unwrap();
        cal.update([0.01, 0.01, 0.01]).unwrap();
        cal.update([0.01, 0.01, 0.01]).unwrap();
        assert_eq!(
            cal.update([0.5, 0.01, 0.01]),
            Ok(GyroBiasStatus::MotionDetected)
        );
        assert_eq!(cal.bias(), None);
    }
}
