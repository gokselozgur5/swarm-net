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

/// Computes Kasten-Young (1989) relative optical air mass for solar elevation in degrees.
pub fn air_mass_kasten_young(elevation_deg: f64) -> Result<f64, SolarError> {
    if !elevation_deg.is_finite() {
        return Err(SolarError::NonFiniteInput);
    }
    let elev = elevation_deg.clamp(0.0, 90.0);
    let zenith = 90.0 - elev;
    let elev_rad = elev.to_radians();
    Ok(1.0
        / (elev_rad.sin() + 0.50572 * (elev + 6.07995).powf(-1.6364))
            .max(1e-6)
            .min(40.0 + zenith * 0.0))
}

/// Computes cosine of incidence angle between sun rays and tilted panel (azimuth-aligned).
pub fn incidence_cosine(elevation_deg: f64, panel_tilt_deg: f64) -> Result<f64, SolarError> {
    if !elevation_deg.is_finite() || !panel_tilt_deg.is_finite() {
        return Err(SolarError::NonFiniteInput);
    }
    if elevation_deg <= 0.0 {
        return Ok(0.0);
    }
    let eff_rad = (elevation_deg + panel_tilt_deg).to_radians();
    Ok(eff_rad.sin().clamp(0.0, 1.0))
}

/// Estimates clear-sky DNI and UAV wing solar harvest power in watts.
pub fn estimate_solar_harvest(
    cfg: &SolarConfig,
    elevation_deg: f64,
) -> Result<SolarEstimate, SolarError> {
    validate_config(cfg)?;
    if !elevation_deg.is_finite() {
        return Err(SolarError::NonFiniteInput);
    }
    if elevation_deg <= 0.0 {
        return Ok(SolarEstimate {
            air_mass: f64::INFINITY,
            dni_wm2: 0.0,
            incidence_cosine: 0.0,
            harvest_power_w: 0.0,
        });
    }
    let am = air_mass_kasten_young(elevation_deg)?;
    let dni = cfg.solar_constant_wm2 * 0.7_f64.powf(am.powf(0.678));
    let cos_inc = incidence_cosine(elevation_deg, cfg.panel_tilt_deg)?;
    let power = dni * cos_inc * cfg.wing_area_m2 * cfg.panel_efficiency;
    Ok(SolarEstimate {
        air_mass: am,
        dni_wm2: dni,
        incidence_cosine: cos_inc,
        harvest_power_w: power,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn zenith_harvest_is_positive_and_bounded() {
        let cfg = SolarConfig::default();
        let est = estimate_solar_harvest(&cfg, 90.0).unwrap();
        assert!((est.air_mass - 1.0).abs() < 0.01);
        assert!(est.dni_wm2 > 900.0 && est.dni_wm2 < 1000.0);
        assert!((est.incidence_cosine - 1.0).abs() < 1e-9);
        assert!(est.harvest_power_w > 200.0);
    }

    #[test]
    fn night_elevation_yields_zero_harvest() {
        let cfg = SolarConfig::default();
        let est = estimate_solar_harvest(&cfg, -5.0).unwrap();
        assert_eq!(est.dni_wm2, 0.0);
        assert_eq!(est.harvest_power_w, 0.0);
    }

    #[test]
    fn invalid_inputs_return_expected_errors() {
        let mut cfg = SolarConfig::default();
        cfg.wing_area_m2 = 0.0;
        assert_eq!(
            estimate_solar_harvest(&cfg, 45.0),
            Err(SolarError::InvalidArea)
        );

        cfg = SolarConfig::default();
        cfg.panel_efficiency = 1.2;
        assert_eq!(
            estimate_solar_harvest(&cfg, 45.0),
            Err(SolarError::InvalidEfficiency)
        );

        assert_eq!(
            estimate_solar_harvest(&SolarConfig::default(), f64::NAN),
            Err(SolarError::NonFiniteInput)
        );
    }

    #[test]
    fn rejects_non_finite_elevation_and_tilt() {
        assert_eq!(
            air_mass_kasten_young(f64::NAN),
            Err(SolarError::NonFiniteInput)
        );
        assert_eq!(
            air_mass_kasten_young(f64::INFINITY),
            Err(SolarError::NonFiniteInput)
        );
        assert_eq!(
            incidence_cosine(f64::NAN, 0.0),
            Err(SolarError::NonFiniteInput)
        );
        assert_eq!(
            incidence_cosine(45.0, f64::NAN),
            Err(SolarError::NonFiniteInput)
        );
        let am = air_mass_kasten_young(90.0).expect("finite elevation");
        assert!((am - 0.9997119918558381).abs() < 1e-12);
        assert_eq!(incidence_cosine(-1.0, 0.0).expect("finite"), 0.0);
        let cos = incidence_cosine(45.0, 0.0).expect("finite");
        assert!((cos - 45.0_f64.to_radians().sin()).abs() < 1e-12);
    }
}
