use std::collections::VecDeque;

/// Configuration for the 3-axis IMU vibration RMS monitor.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct VibrationConfig {
    pub window_size: usize,
    pub rms_warn_mps2: f64,
    pub clip_limit_mps2: f64,
}

/// Snapshot of current vibration RMS and alert flags.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct VibrationStatus {
    pub rms_xyz: [f64; 3],
    pub rms_total: f64,
    pub imbalance_alert: bool,
    pub clipping_alert: bool,
    pub sample_count: usize,
}

/// Sliding-window 3-axis accelerometer RMS vibration monitor.
#[derive(Debug, Clone)]
pub struct VibrationMonitor {
    config: VibrationConfig,
    samples: VecDeque<[f64; 3]>,
}

impl VibrationMonitor {
    /// Creates a new monitor after validating window and threshold bounds.
    pub fn new(config: VibrationConfig) -> Result<Self, &'static str> {
        if config.window_size == 0 {
            return Err("window_size must be greater than zero");
        }
        if !config.rms_warn_mps2.is_finite() || config.rms_warn_mps2 <= 0.0 {
            return Err("rms_warn_mps2 must be finite and positive");
        }
        if !config.clip_limit_mps2.is_finite() || config.clip_limit_mps2 <= 0.0 {
            return Err("clip_limit_mps2 must be finite and positive");
        }
        Ok(Self {
            config,
            samples: VecDeque::with_capacity(config.window_size),
        })
    }

    /// Pushes a 3-axis accelerometer sample and returns the updated status.
    pub fn push_sample(&mut self, sample: [f64; 3]) -> Result<VibrationStatus, &'static str> {
        if !is_valid_sample(sample) {
            return Err("accelerometer sample contains non-finite value");
        }
        if self.samples.len() == self.config.window_size {
            self.samples.pop_front();
        }
        self.samples.push_back(sample);
        Ok(self.status())
    }

    /// Computes per-axis and total RMS vibration and alert flags over the window.
    pub fn status(&self) -> VibrationStatus {
        let count = self.samples.len();
        if count == 0 {
            return VibrationStatus {
                rms_xyz: [0.0; 3],
                rms_total: 0.0,
                imbalance_alert: false,
                clipping_alert: false,
                sample_count: 0,
            };
        }
        let mut sum_sq = [0.0; 3];
        let mut clipping = false;
        for s in &self.samples {
            for i in 0..3 {
                sum_sq[i] += s[i] * s[i];
                if s[i].abs() >= self.config.clip_limit_mps2 {
                    clipping = true;
                }
            }
        }
        let n = count as f64;
        let rms_xyz = [
            (sum_sq[0] / n).sqrt(),
            (sum_sq[1] / n).sqrt(),
            (sum_sq[2] / n).sqrt(),
        ];
        let rms_total = (rms_xyz[0].powi(2) + rms_xyz[1].powi(2) + rms_xyz[2].powi(2)).sqrt();
        VibrationStatus {
            rms_xyz,
            rms_total,
            imbalance_alert: rms_total >= self.config.rms_warn_mps2,
            clipping_alert: clipping,
            sample_count: count,
        }
    }

    /// Clears all buffered samples.
    pub fn reset(&mut self) {
        self.samples.clear();
    }
}

/// Returns true if all three acceleration components are finite.
pub fn is_valid_sample(sample: [f64; 3]) -> bool {
    sample.iter().all(|v| v.is_finite())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cfg() -> VibrationConfig {
        VibrationConfig {
            window_size: 4,
            rms_warn_mps2: 5.0,
            clip_limit_mps2: 16.0,
        }
    }

    #[test]
    fn rejects_invalid_config_and_nan_sample() {
        assert!(VibrationMonitor::new(VibrationConfig {
            window_size: 0,
            ..cfg()
        })
        .is_err());
        assert!(VibrationMonitor::new(VibrationConfig {
            rms_warn_mps2: f64::NAN,
            ..cfg()
        })
        .is_err());
        let mut mon = VibrationMonitor::new(cfg()).unwrap();
        assert!(mon.push_sample([0.0, f64::NAN, 0.0]).is_err());
    }

    #[test]
    fn computes_rms_and_imbalance_alert() {
        let mut mon = VibrationMonitor::new(cfg()).unwrap();
        assert_eq!(mon.status().sample_count, 0);
        mon.push_sample([3.0, 4.0, 0.0]).unwrap();
        let st = mon.push_sample([3.0, 4.0, 0.0]).unwrap();
        assert!((st.rms_total - 5.0).abs() < 1e-9);
        assert!(st.imbalance_alert);
        assert!(!st.clipping_alert);
    }

    #[test]
    fn detects_clipping_and_evicts_old_samples() {
        let mut mon = VibrationMonitor::new(cfg()).unwrap();
        mon.push_sample([16.5, 0.0, 0.0]).unwrap();
        assert!(mon.status().clipping_alert);
        for _ in 0..4 {
            mon.push_sample([0.1, 0.1, 0.1]).unwrap();
        }
        assert!(!mon.status().clipping_alert);
        mon.reset();
        assert_eq!(mon.status().sample_count, 0);
    }
}
