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
}

/// Returns true if all three acceleration components are finite.
pub fn is_valid_sample(sample: [f64; 3]) -> bool {
    sample.iter().all(|v| v.is_finite())
}
