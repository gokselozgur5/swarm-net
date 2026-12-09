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

    /// Applies hard-iron subtraction, soft-iron matrix multiplication, and norm check.
    pub fn calibrate(&self, raw: [f64; 3]) -> Result<CalibratedMag, MagCalError> {
        if !raw.iter().all(|v| v.is_finite()) {
            return Err(MagCalError::NonFiniteInput);
        }
        let shifted = [
            raw[0] - self.config.hard_iron[0],
            raw[1] - self.config.hard_iron[1],
            raw[2] - self.config.hard_iron[2],
        ];
        let mut calibrated = [0.0; 3];
        for (r, row) in self.config.soft_iron.iter().enumerate() {
            calibrated[r] = row[0] * shifted[0] + row[1] * shifted[1] + row[2] * shifted[2];
        }
        let norm_ut =
            (calibrated[0].powi(2) + calibrated[1].powi(2) + calibrated[2].powi(2)).sqrt();
        let anomaly = (norm_ut - self.config.expected_norm_ut).abs() > self.config.max_norm_dev_ut;
        Ok(CalibratedMag {
            raw,
            calibrated,
            norm_ut,
            anomaly,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn base_cfg() -> MagCalibrationConfig {
        MagCalibrationConfig {
            hard_iron: [10.0, -5.0, 2.0],
            soft_iron: [[1.0, 0.0, 0.0], [0.0, 2.0, 0.0], [0.0, 0.0, 0.5]],
            expected_norm_ut: 50.0,
            max_norm_dev_ut: 5.0,
        }
    }

    #[test]
    fn calibrates_and_detects_anomaly() {
        let cal = MagCalibrator::new(base_cfg()).unwrap();
        let res = cal.calibrate([40.0, 15.0, 2.0]).unwrap();
        assert!((res.calibrated[0] - 30.0).abs() < 1e-9);
        assert!((res.calibrated[1] - 40.0).abs() < 1e-9);
        assert!((res.norm_ut - 50.0).abs() < 1e-9);
        assert!(!res.anomaly);

        let anom = cal.calibrate([80.0, 15.0, 2.0]).unwrap();
        assert!(anom.anomaly);
    }

    #[test]
    fn rejects_invalid_config_and_non_finite_input() {
        let mut bad = base_cfg();
        bad.expected_norm_ut = 0.0;
        assert_eq!(MagCalibrator::new(bad), Err(MagCalError::InvalidConfig));

        let cal = MagCalibrator::new(base_cfg()).unwrap();
        assert_eq!(
            cal.calibrate([f64::NAN, 0.0, 0.0]),
            Err(MagCalError::NonFiniteInput)
        );
    }
}
