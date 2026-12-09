//! Pitot-static differential pressure calibrator and IAS/CAS converter.

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum PitotCalibratorError {
    NonFiniteParameter,
    InvalidAirDensity,
    InvalidScaleFactor,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PitotCalibratorConfig {
    pub air_density_kg_m3: f64,
    pub installation_scale: f64,
    pub zero_offset_pa: f64,
}

impl Default for PitotCalibratorConfig {
    fn default() -> Self {
        Self {
            air_density_kg_m3: 1.225,
            installation_scale: 1.0,
            zero_offset_pa: 0.0,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PitotStaticCalibrator {
    config: PitotCalibratorConfig,
}

impl PitotStaticCalibrator {
    /// Creates a new calibrator after validating density, scale, and offset.
    pub fn new(config: PitotCalibratorConfig) -> Result<Self, PitotCalibratorError> {
        if !config.air_density_kg_m3.is_finite()
            || !config.installation_scale.is_finite()
            || !config.zero_offset_pa.is_finite()
        {
            return Err(PitotCalibratorError::NonFiniteParameter);
        }
        if config.air_density_kg_m3 <= 0.0 {
            return Err(PitotCalibratorError::InvalidAirDensity);
        }
        if config.installation_scale <= 0.0 {
            return Err(PitotCalibratorError::InvalidScaleFactor);
        }
        Ok(Self { config })
    }

    /// Updates zero-offset bias from the mean of finite static pressure samples.
    pub fn calibrate_zero_offset(
        &mut self,
        static_samples_pa: &[f64],
    ) -> Result<f64, PitotCalibratorError> {
        if static_samples_pa.is_empty() || static_samples_pa.iter().any(|v| !v.is_finite()) {
            return Err(PitotCalibratorError::NonFiniteParameter);
        }
        let sum: f64 = static_samples_pa.iter().sum();
        self.config.zero_offset_pa = sum / static_samples_pa.len() as f64;
        Ok(self.config.zero_offset_pa)
    }

    /// Returns zero-offset corrected and non-negative clamped dynamic pressure in Pascals.
    pub fn corrected_dynamic_pressure_pa(
        &self,
        raw_diff_pa: f64,
    ) -> Result<f64, PitotCalibratorError> {
        if !raw_diff_pa.is_finite() {
            return Err(PitotCalibratorError::NonFiniteParameter);
        }
        Ok((raw_diff_pa - self.config.zero_offset_pa).max(0.0))
    }

    /// Computes indicated airspeed (IAS) in m/s from zero-offset corrected pressure.
    pub fn indicated_airspeed_mps(&self, raw_diff_pa: f64) -> Result<f64, PitotCalibratorError> {
        let q_pa = self.corrected_dynamic_pressure_pa(raw_diff_pa)?;
        Ok((2.0 * q_pa / self.config.air_density_kg_m3).sqrt())
    }

    /// Computes calibrated airspeed (CAS) in m/s with installation-error scale factor.
    pub fn calibrated_airspeed_mps(&self, raw_diff_pa: f64) -> Result<f64, PitotCalibratorError> {
        let q_pa =
            self.corrected_dynamic_pressure_pa(raw_diff_pa)? * self.config.installation_scale;
        Ok((2.0 * q_pa / self.config.air_density_kg_m3).sqrt())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_invalid_config_parameters() {
        assert_eq!(
            PitotStaticCalibrator::new(PitotCalibratorConfig {
                air_density_kg_m3: 0.0,
                ..Default::default()
            }),
            Err(PitotCalibratorError::InvalidAirDensity)
        );
        assert_eq!(
            PitotStaticCalibrator::new(PitotCalibratorConfig {
                installation_scale: -1.0,
                ..Default::default()
            }),
            Err(PitotCalibratorError::InvalidScaleFactor)
        );
        assert_eq!(
            PitotStaticCalibrator::new(PitotCalibratorConfig {
                zero_offset_pa: f64::NAN,
                ..Default::default()
            }),
            Err(PitotCalibratorError::NonFiniteParameter)
        );
    }

    #[test]
    fn calibrates_zero_offset_clamps_and_converts_ias_cas() {
        let mut cal = PitotStaticCalibrator::new(PitotCalibratorConfig {
            air_density_kg_m3: 1.225,
            installation_scale: 1.04,
            zero_offset_pa: 0.0,
        })
        .unwrap();
        let bias = cal.calibrate_zero_offset(&[10.0, 14.0, 12.0]).unwrap();
        assert!((bias - 12.0).abs() < 1e-12);
        assert_eq!(cal.corrected_dynamic_pressure_pa(5.0).unwrap(), 0.0);
        let ias = cal.indicated_airspeed_mps(624.5).unwrap();
        let cas = cal.calibrated_airspeed_mps(624.5).unwrap();
        assert!((ias - (2.0 * 612.5 / 1.225_f64).sqrt()).abs() < 1e-9);
        assert!((cas - (2.0 * 612.5 * 1.04 / 1.225_f64).sqrt()).abs() < 1e-9);
    }

    #[test]
    fn rejects_non_finite_runtime_inputs() {
        let mut cal = PitotStaticCalibrator::new(PitotCalibratorConfig::default()).unwrap();
        assert_eq!(
            cal.calibrate_zero_offset(&[]),
            Err(PitotCalibratorError::NonFiniteParameter)
        );
        assert_eq!(
            cal.corrected_dynamic_pressure_pa(f64::INFINITY),
            Err(PitotCalibratorError::NonFiniteParameter)
        );
    }
}
