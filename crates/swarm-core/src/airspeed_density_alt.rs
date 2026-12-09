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

/// Compute air density in kg/m^3 using the ideal gas law.
pub fn compute_air_density_kg_m3(static_pressure_pa: f64, oat_kelvin: f64) -> f64 {
    static_pressure_pa / (R_AIR_J_PER_KG_K * oat_kelvin)
}

/// Compute ISA density altitude in meters from air density in kg/m^3.
pub fn compute_density_altitude_m(air_density_kg_m3: f64) -> f64 {
    let exponent = (R_AIR_J_PER_KG_K * ISA_LAPSE_RATE_K_PER_M)
        / (GRAVITY_MPS2 - R_AIR_J_PER_KG_K * ISA_LAPSE_RATE_K_PER_M);
    let ratio = air_density_kg_m3 / ISA_RHO0_KG_M3;
    (ISA_SEA_LEVEL_TEMP_K / ISA_LAPSE_RATE_K_PER_M) * (1.0 - ratio.powf(exponent))
}

/// Convert indicated airspeed (m/s) to true airspeed (m/s) from air density.
pub fn ias_to_tas_mps(ias_mps: f64, air_density_kg_m3: f64) -> f64 {
    ias_mps * (ISA_RHO0_KG_M3 / air_density_kg_m3).sqrt()
}

/// Validate inputs and compute air density, density altitude, and TAS.
pub fn evaluate_air_data(sample: &AirDataSample) -> Result<AirDataResult, DensityAltError> {
    validate_air_data(sample)?;
    let air_density_kg_m3 = compute_air_density_kg_m3(sample.static_pressure_pa, sample.oat_kelvin);
    let density_altitude_m = compute_density_altitude_m(air_density_kg_m3);
    let tas_mps = ias_to_tas_mps(sample.ias_mps, air_density_kg_m3);
    Ok(AirDataResult {
        air_density_kg_m3,
        density_altitude_m,
        tas_mps,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sea_level_isa_matches_nominal() {
        let sample = AirDataSample {
            static_pressure_pa: ISA_SEA_LEVEL_PRESSURE_PA,
            oat_kelvin: ISA_SEA_LEVEL_TEMP_K,
            ias_mps: 30.0,
        };
        let res = evaluate_air_data(&sample).unwrap();
        assert!((res.air_density_kg_m3 - ISA_RHO0_KG_M3).abs() < 1e-3);
        assert!(res.density_altitude_m.abs() < 1.0);
        assert!((res.tas_mps - 30.0).abs() < 0.02);
    }

    #[test]
    fn hot_high_increases_density_altitude_and_tas() {
        let sample = AirDataSample {
            static_pressure_pa: 80_000.0,
            oat_kelvin: 303.15,
            ias_mps: 25.0,
        };
        let res = evaluate_air_data(&sample).unwrap();
        assert!(res.air_density_kg_m3 < ISA_RHO0_KG_M3);
        assert!(res.density_altitude_m > 2_000.0);
        assert!(res.tas_mps > sample.ias_mps);
    }

    #[test]
    fn rejects_invalid_inputs() {
        let bad_p = AirDataSample {
            static_pressure_pa: 0.0,
            oat_kelvin: 288.15,
            ias_mps: 20.0,
        };
        assert_eq!(
            evaluate_air_data(&bad_p),
            Err(DensityAltError::InvalidPressure)
        );
        let bad_t = AirDataSample {
            static_pressure_pa: 101325.0,
            oat_kelvin: f64::NAN,
            ias_mps: 20.0,
        };
        assert_eq!(
            evaluate_air_data(&bad_t),
            Err(DensityAltError::InvalidTemperature)
        );
        let bad_ias = AirDataSample {
            static_pressure_pa: 101325.0,
            oat_kelvin: 288.15,
            ias_mps: -1.0,
        };
        assert_eq!(
            evaluate_air_data(&bad_ias),
            Err(DensityAltError::InvalidAirspeed)
        );
    }
}
