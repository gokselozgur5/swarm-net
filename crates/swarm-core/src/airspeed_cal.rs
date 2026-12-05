//! Pitot-static airspeed calibration and IAS/CAS/TAS conversion primitives.

use crate::propeller_efficiency::{SEA_LEVEL_DENSITY_KG_M3, SEA_LEVEL_PRESSURE_PA};

pub const SEA_LEVEL_SPEED_OF_SOUND_MPS: f64 = 340.294;

#[derive(Debug, Clone, PartialEq)]
pub enum AirspeedCalError {
    InvalidPressure,
    InvalidCalibration,
    InvalidSpeed,
    InvalidDensity,
    InsufficientSamples,
    DegenerateFit,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PitotCalibration {
    pub scale_factor: f64,
    pub zero_offset_pa: f64,
    pub max_dp_pa: f64,
}

impl Default for PitotCalibration {
    fn default() -> Self {
        Self { scale_factor: 1.0, zero_offset_pa: 0.0, max_dp_pa: 50_000.0 }
    }
}

impl PitotCalibration {
    pub fn validate(&self) -> Result<(), AirspeedCalError> {
        if !self.scale_factor.is_finite() || self.scale_factor <= 0.0 {
            return Err(AirspeedCalError::InvalidCalibration);
        }
        if !self.zero_offset_pa.is_finite() || !self.max_dp_pa.is_finite() || self.max_dp_pa <= 0.0 {
            return Err(AirspeedCalError::InvalidCalibration);
        }
        Ok(())
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AirspeedEstimate {
    pub corrected_dp_pa: f64,
    pub ias_mps: f64,
    pub cas_mps: f64,
    pub tas_mps: f64,
    pub air_density_kg_m3: f64,
}

pub fn correct_differential_pressure_pa(raw_dp_pa: f64, cal: &PitotCalibration) -> Result<f64, AirspeedCalError> {
    cal.validate()?;
    if !raw_dp_pa.is_finite() || raw_dp_pa > cal.max_dp_pa {
        return Err(AirspeedCalError::InvalidPressure);
    }
    Ok((cal.scale_factor * (raw_dp_pa - cal.zero_offset_pa)).max(0.0))
}

pub fn dp_to_ias_mps(dp_pa: f64) -> Result<f64, AirspeedCalError> {
    if !dp_pa.is_finite() || dp_pa < 0.0 {
        return Err(AirspeedCalError::InvalidPressure);
    }
    Ok((2.0 * dp_pa / SEA_LEVEL_DENSITY_KG_M3).sqrt())
}

pub fn dp_to_cas_mps(corrected_dp_pa: f64) -> Result<f64, AirspeedCalError> {
    if !corrected_dp_pa.is_finite() || corrected_dp_pa < 0.0 {
        return Err(AirspeedCalError::InvalidPressure);
    }
    let ratio = (corrected_dp_pa / SEA_LEVEL_PRESSURE_PA + 1.0).powf(2.0 / 7.0) - 1.0;
    Ok(SEA_LEVEL_SPEED_OF_SOUND_MPS * (5.0 * ratio).sqrt())
}

fn validate_speed_and_density(speed_mps: f64, air_density_kg_m3: f64) -> Result<(), AirspeedCalError> {
    if !speed_mps.is_finite() || speed_mps < 0.0 {
        return Err(AirspeedCalError::InvalidSpeed);
    }
    if !air_density_kg_m3.is_finite() || air_density_kg_m3 <= 0.0 {
        return Err(AirspeedCalError::InvalidDensity);
    }
    Ok(())
}

pub fn cas_to_tas_mps(cas_mps: f64, air_density_kg_m3: f64) -> Result<f64, AirspeedCalError> {
    validate_speed_and_density(cas_mps, air_density_kg_m3)?;
    Ok(cas_mps * (SEA_LEVEL_DENSITY_KG_M3 / air_density_kg_m3).sqrt())
}

pub fn tas_to_cas_mps(tas_mps: f64, air_density_kg_m3: f64) -> Result<f64, AirspeedCalError> {
    validate_speed_and_density(tas_mps, air_density_kg_m3)?;
    Ok(tas_mps * (air_density_kg_m3 / SEA_LEVEL_DENSITY_KG_M3).sqrt())
}
