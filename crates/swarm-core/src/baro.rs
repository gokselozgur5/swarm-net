//! Barometric altitude estimation, QNH calibration, and variometer filtering.

/// Standard ISA sea-level pressure in hectopascals (hPa).
pub const ISA_SEA_LEVEL_HPA: f64 = 1013.25;

/// Errors returned by barometric altitude calculations.
#[derive(Debug, Clone, PartialEq)]
pub enum BaroError {
    InvalidPressure,
    InvalidQnh,
    InvalidDt,
}

/// Configuration for the barometric altimeter filter.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BaroConfig {
    pub qnh_hpa: f64,
    pub alt_alpha: f64,
    pub vario_alpha: f64,
}

impl Default for BaroConfig {
    fn default() -> Self {
        Self {
            qnh_hpa: ISA_SEA_LEVEL_HPA,
            alt_alpha: 0.35,
            vario_alpha: 0.25,
        }
    }
}

/// Filtered barometric altitude and vertical speed output.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BaroReading {
    pub pressure_hpa: f64,
    pub altitude_m: f64,
    pub vertical_speed_mps: f64,
}

/// Convert static pressure (hPa) to altitude (m) using the ISA hypsometric formula.
pub fn pressure_to_altitude(pressure_hpa: f64, qnh_hpa: f64) -> Result<f64, BaroError> {
    if !pressure_hpa.is_finite() || pressure_hpa <= 0.0 {
        return Err(BaroError::InvalidPressure);
    }
    if !qnh_hpa.is_finite() || qnh_hpa <= 0.0 {
        return Err(BaroError::InvalidQnh);
    }
    Ok(44330.0 * (1.0 - (pressure_hpa / qnh_hpa).powf(0.19029495718)))
}

/// Compute QNH sea-level pressure (hPa) from measured pressure and known field elevation.
pub fn calibrate_qnh(pressure_hpa: f64, known_altitude_m: f64) -> Result<f64, BaroError> {
    if !pressure_hpa.is_finite() || pressure_hpa <= 0.0 {
        return Err(BaroError::InvalidPressure);
    }
    let ratio = 1.0 - (known_altitude_m / 44330.0);
    if !ratio.is_finite() || ratio <= 0.0 {
        return Err(BaroError::InvalidQnh);
    }
    Ok(pressure_hpa / ratio.powf(5.25587611))
}
