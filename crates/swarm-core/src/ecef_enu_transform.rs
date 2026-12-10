/// WGS84 semi-major axis in meters.
pub const WGS84_A: f64 = 6_378_137.0;
/// WGS84 flattening factor.
pub const WGS84_F: f64 = 1.0 / 298.257_223_563;
/// WGS84 first eccentricity squared.
pub const WGS84_E2: f64 = WGS84_F * (2.0 - WGS84_F);

/// Geodetic coordinates in degrees and meters above WGS84 ellipsoid.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GeodeticCoord {
    pub lat_deg: f64,
    pub lon_deg: f64,
    pub alt_m: f64,
}

/// Earth-Centered, Earth-Fixed (ECEF) coordinates in meters.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EcefCoord {
    pub x_m: f64,
    pub y_m: f64,
    pub z_m: f64,
}

/// Local East-North-Up (ENU) coordinates in meters.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EnuCoord {
    pub east_m: f64,
    pub north_m: f64,
    pub up_m: f64,
}

/// Validation errors for coordinate transformations.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CoordError {
    NonFiniteInput,
    LatitudeOutOfRange,
    LongitudeOutOfRange,
}

/// Validates geodetic coordinates for finiteness and lat/lon bounds.
pub fn validate_geodetic(c: &GeodeticCoord) -> Result<(), CoordError> {
    if !c.lat_deg.is_finite() || !c.lon_deg.is_finite() || !c.alt_m.is_finite() {
        return Err(CoordError::NonFiniteInput);
    }
    if !(-90.0..=90.0).contains(&c.lat_deg) {
        return Err(CoordError::LatitudeOutOfRange);
    }
    if !(-180.0..=180.0).contains(&c.lon_deg) {
        return Err(CoordError::LongitudeOutOfRange);
    }
    Ok(())
}
