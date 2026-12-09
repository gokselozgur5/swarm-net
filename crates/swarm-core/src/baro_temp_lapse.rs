//! Non-standard ISA temperature-lapse-rate hypsometric barometric altitude converter.

const G0: f64 = 9.80665;
const R_AIR: f64 = 287.05287;
const EPS_LAPSE: f64 = 1e-12;

/// Configuration for non-standard hypsometric pressure-to-MSL altitude conversion.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BaroTempLapseConfig {
    /// Reference sea-level (or datum) pressure in Pascals.
    pub ref_pressure_pa: f64,
    /// Reference sea-level (or datum) temperature in Kelvin.
    pub ref_temp_k: f64,
    /// Temperature lapse rate in K/m (positive when temperature decreases with altitude).
    pub lapse_rate_k_per_m: f64,
}

impl Default for BaroTempLapseConfig {
    fn default() -> Self {
        Self {
            ref_pressure_pa: 101_325.0,
            ref_temp_k: 288.15,
            lapse_rate_k_per_m: 0.0065,
        }
    }
}

/// Validation errors for barometric lapse-rate conversion.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BaroTempLapseError {
    NonFiniteInput,
    NonPositivePressure,
    NonPositiveTemperature,
}

fn validate_inputs(pressure_pa: f64, cfg: BaroTempLapseConfig) -> Result<(), BaroTempLapseError> {
    if !pressure_pa.is_finite()
        || !cfg.ref_pressure_pa.is_finite()
        || !cfg.ref_temp_k.is_finite()
        || !cfg.lapse_rate_k_per_m.is_finite()
    {
        return Err(BaroTempLapseError::NonFiniteInput);
    }
    if pressure_pa <= 0.0 || cfg.ref_pressure_pa <= 0.0 {
        return Err(BaroTempLapseError::NonPositivePressure);
    }
    if cfg.ref_temp_k <= 0.0 {
        return Err(BaroTempLapseError::NonPositiveTemperature);
    }
    Ok(())
}

/// Convert static barometric pressure (Pa) to MSL altitude (m) using a non-standard lapse rate.
pub fn pressure_to_msl_m(
    pressure_pa: f64,
    cfg: BaroTempLapseConfig,
) -> Result<f64, BaroTempLapseError> {
    validate_inputs(pressure_pa, cfg)?;
    let ratio = pressure_pa / cfg.ref_pressure_pa;
    if cfg.lapse_rate_k_per_m.abs() < EPS_LAPSE {
        return Ok((R_AIR * cfg.ref_temp_k / G0) * (1.0 / ratio).ln());
    }
    let exp = (R_AIR * cfg.lapse_rate_k_per_m) / G0;
    Ok((cfg.ref_temp_k / cfg.lapse_rate_k_per_m) * (1.0 - ratio.powf(exp)))
}
