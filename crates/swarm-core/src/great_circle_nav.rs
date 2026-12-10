//! Spherical great-circle navigation utilities.

/// Default Earth radius in meters (WGS84 mean radius).
pub const EARTH_RADIUS_M: f64 = 6_371_008.8;

/// A geographic coordinate in decimal degrees.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GeoPoint {
    pub lat_deg: f64,
    pub lon_deg: f64,
}

/// Errors returned by great-circle navigation solvers.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NavError {
    NonFiniteInput,
    LatitudeOutOfRange,
    LongitudeOutOfRange,
    InvalidRadius,
}

impl GeoPoint {
    /// Creates a validated [`GeoPoint`] in decimal degrees.
    pub fn new(lat_deg: f64, lon_deg: f64) -> Result<Self, NavError> {
        if !lat_deg.is_finite() || !lon_deg.is_finite() {
            return Err(NavError::NonFiniteInput);
        }
        if !(-90.0..=90.0).contains(&lat_deg) {
            return Err(NavError::LatitudeOutOfRange);
        }
        if !(-180.0..=180.0).contains(&lon_deg) {
            return Err(NavError::LongitudeOutOfRange);
        }
        Ok(Self { lat_deg, lon_deg })
    }
}

pub(crate) fn validate_radius(radius_m: f64) -> Result<f64, NavError> {
    if !radius_m.is_finite() || radius_m <= 0.0 {
        return Err(NavError::InvalidRadius);
    }
    Ok(radius_m)
}
