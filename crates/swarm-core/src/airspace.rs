//! 3D airspace corridor and deconfliction primitives for swarm operations.

use crate::vec3::Vec3;

#[derive(Debug, Clone, PartialEq)]
pub enum AirspaceError {
    InvalidAltitudeBand,
    DuplicateCorridor(String),
    CorridorNotFound(String),
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AltitudeBand {
    pub min_alt_m: f64,
    pub max_alt_m: f64,
}

impl AltitudeBand {
    pub fn new(min_alt_m: f64, max_alt_m: f64) -> Result<Self, AirspaceError> {
        if !min_alt_m.is_finite() || !max_alt_m.is_finite() || min_alt_m >= max_alt_m {
            return Err(AirspaceError::InvalidAltitudeBand);
        }
        Ok(Self { min_alt_m, max_alt_m })
    }

    pub fn contains(&self, alt_m: f64) -> bool {
        alt_m >= self.min_alt_m && alt_m <= self.max_alt_m
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct AirspaceCorridor {
    pub id: String,
    pub start: Vec3,
    pub end: Vec3,
    pub radius_m: f64,
    pub band: AltitudeBand,
}
