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
    pub fn calibrate_zero_offset(&mut self, static_samples_pa: &[f64]) -> Result<f64, PitotCalibratorError> {
        if static_samples_pa.is_empty() || static_samples_pa.iter().any(|v| !v.is_finite()) {
            return Err(PitotCalibratorError::NonFiniteParameter);
        }
        let sum: f64 = static_samples_pa.iter().sum();
        self.config.zero_offset_pa = sum / static_samples_pa.len() as f64;
        Ok(self.config.zero_offset_pa)
    }

    /// Returns zero-offset corrected and non-negative clamped dynamic pressure in Pascals.
    pub fn corrected_dynamic_pressure_pa(&self, raw_diff_pa: f64) -> Result<f64, PitotCalibratorError> {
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
        let q_pa = self.corrected_dynamic_pressure_pa(raw_diff_pa)? * self.config.installation_scale;
        Ok((2.0 * q_pa / self.config.air_density_kg_m3).sqrt())
    }
}
