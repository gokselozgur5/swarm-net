//! Clear-sky solar irradiance and UAV wing power harvest estimator.

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SolarConfig {
    pub wing_area_m2: f64,
    pub panel_efficiency: f64,
    pub panel_tilt_deg: f64,
    pub solar_constant_wm2: f64,
}

impl Default for SolarConfig {
    fn default() -> Self {
        Self {
            wing_area_m2: 1.2,
            panel_efficiency: 0.22,
            panel_tilt_deg: 0.0,
            solar_constant_wm2: 1361.0,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum SolarError {
    NonFiniteInput,
    InvalidArea,
    InvalidEfficiency,
    InvalidTilt,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SolarEstimate {
    pub air_mass: f64,
    pub dni_wm2: f64,
    pub incidence_cosine: f64,
    pub harvest_power_w: f64,
}

pub fn validate_config(cfg: &SolarConfig) -> Result<(), SolarError> {
    if !cfg.wing_area_m2.is_finite()
        || !cfg.panel_efficiency.is_finite()
        || !cfg.panel_tilt_deg.is_finite()
        || !cfg.solar_constant_wm2.is_finite()
    {
        return Err(SolarError::NonFiniteInput);
    }
    if cfg.wing_area_m2 <= 0.0 || cfg.solar_constant_wm2 < 0.0 {
        return Err(SolarError::InvalidArea);
    }
    if !(0.0..=1.0).contains(&cfg.panel_efficiency) {
        return Err(SolarError::InvalidEfficiency);
    }
    if !(0.0..=90.0).contains(&cfg.panel_tilt_deg) {
        return Err(SolarError::InvalidTilt);
    }
    Ok(())
}
