/// Satellite line-of-sight angles in degrees.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SatGeometry {
    pub elevation_deg: f64,
    pub azimuth_deg: f64,
}

/// Dilution of precision metrics extracted from 4x4 normal-matrix inversion.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DopMetrics {
    pub gdop: f64,
    pub pdop: f64,
    pub hdop: f64,
    pub vdop: f64,
}

/// Errors returned by GNSS DOP geometry evaluation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DopError {
    InsufficientSatellites,
    NonFiniteInput,
    SingularGeometry,
}

/// Validates satellite count and finite angle inputs.
pub fn validate_satellites(sats: &[SatGeometry]) -> Result<(), DopError> {
    if sats.len() < 4 {
        return Err(DopError::InsufficientSatellites);
    }
    for s in sats {
        if !s.elevation_deg.is_finite() || !s.azimuth_deg.is_finite() {
            return Err(DopError::NonFiniteInput);
        }
    }
    Ok(())
}
