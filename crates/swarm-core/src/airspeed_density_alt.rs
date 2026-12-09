//! ISA air density, density altitude, and IAS-to-TAS converter.

pub const ISA_SEA_LEVEL_PRESSURE_PA: f64 = 101_325.0;
pub const ISA_SEA_LEVEL_TEMP_K: f64 = 288.15;
pub const ISA_LAPSE_RATE_K_PER_M: f64 = 0.0065;
pub const ISA_RHO0_KG_M3: f64 = 1.225;
pub const R_AIR_J_PER_KG_K: f64 = 287.05;
pub const GRAVITY_MPS2: f64 = 9.80665;

/// Validation and computation errors for air data conversion.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DensityAltError {
    InvalidPressure,
    InvalidTemperature,
    InvalidAirspeed,
}

/// Static pressure, outside air temperature, and indicated airspeed.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AirDataSample {
    pub static_pressure_pa: f64,
    pub oat_kelvin: f64,
    pub ias_mps: f64,
}

/// Computed air density, density altitude, and true airspeed.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AirDataResult {
    pub air_density_kg_m3: f64,
    pub density_altitude_m: f64,
    pub tas_mps: f64,
}

/// Validate that pressure and temperature are finite positive and IAS is finite non-negative.
pub fn validate_air_data(sample: &AirDataSample) -> Result<(), DensityAltError> {
    if !sample.static_pressure_pa.is_finite() || sample.static_pressure_pa <= 0.0 {
        return Err(DensityAltError::InvalidPressure);
    }
    if !sample.oat_kelvin.is_finite() || sample.oat_kelvin <= 0.0 {
        return Err(DensityAltError::InvalidTemperature);
    }
    if !sample.ias_mps.is_finite() || sample.ias_mps < 0.0 {
        return Err(DensityAltError::InvalidAirspeed);
    }
    Ok(())
}
