//! Pitot-static airspeed calibration and IAS/CAS/TAS conversion primitives.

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
