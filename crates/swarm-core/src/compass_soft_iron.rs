//! 3D hard-iron bias and 3x3 soft-iron matrix magnetometer calibration.

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MagCalibrationConfig {
    pub hard_iron: [f64; 3],
    pub soft_iron: [[f64; 3]; 3],
    pub expected_norm_ut: f64,
    pub max_norm_dev_ut: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CalibratedMag {
    pub raw: [f64; 3],
    pub calibrated: [f64; 3],
    pub norm_ut: f64,
    pub anomaly: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MagCalError {
    NonFiniteInput,
    InvalidConfig,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MagCalibrator {
    config: MagCalibrationConfig,
}

impl MagCalibrator {
    /// Creates a new calibrator after validating all configuration values.
    pub fn new(config: MagCalibrationConfig) -> Result<Self, MagCalError> {
        let valid_hi = config.hard_iron.iter().all(|v| v.is_finite());
        let valid_si = config.soft_iron.iter().flatten().all(|v| v.is_finite());
        let valid_norm = config.expected_norm_ut.is_finite()
            && config.expected_norm_ut > 0.0
            && config.max_norm_dev_ut.is_finite()
            && config.max_norm_dev_ut >= 0.0;
        if !(valid_hi && valid_si && valid_norm) {
            return Err(MagCalError::InvalidConfig);
        }
        Ok(Self { config })
    }
}
