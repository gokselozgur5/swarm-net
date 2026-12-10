//! WGS84 UTM zone selector and Transverse Mercator projector.

/// Errors returned by UTM projection routines.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum UtmZoneError {
    /// Latitude or longitude is NaN or infinite.
    NonFiniteCoordinate,
    /// Latitude is outside the UTM bounds [-80.0, 84.0] degrees.
    PolarLatitudeOutOfBounds,
    /// Longitude is outside [-180.0, 180.0] degrees.
    LongitudeOutOfBounds,
}

/// Projected UTM coordinate and zone metadata.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct UtmProjection {
    /// UTM zone number in [1, 60].
    pub zone: u8,
    /// Hemisphere designator ('N' or 'S').
    pub hemisphere: char,
    /// Easting in meters.
    pub easting: f64,
    /// Northing in meters.
    pub northing: f64,
    /// Meridian convergence angle in radians.
    pub convergence_rad: f64,
}

/// Validates geodetic latitude and longitude in degrees.
pub fn validate_lat_lon(lat_deg: f64, lon_deg: f64) -> Result<(), UtmZoneError> {
    if !lat_deg.is_finite() || !lon_deg.is_finite() {
        return Err(UtmZoneError::NonFiniteCoordinate);
    }
    if !(-80.0..=84.0).contains(&lat_deg) {
        return Err(UtmZoneError::PolarLatitudeOutOfBounds);
    }
    if !(-180.0..=180.0).contains(&lon_deg) {
        return Err(UtmZoneError::LongitudeOutOfBounds);
    }
    Ok(())
}
