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
}
