//! WGS84 geodetic (LLA), ECEF, and local tangent ENU frame conversions.

/// WGS84 semi-major equatorial radius in meters.
pub const WGS84_A: f64 = 6_378_137.0;
/// WGS84 flattening factor (`1 / 298.257223563`).
pub const WGS84_F: f64 = 1.0 / 298.257_223_563;
/// WGS84 semi-minor polar radius in meters.
pub const WGS84_B: f64 = WGS84_A * (1.0 - WGS84_F);
/// WGS84 first eccentricity squared (`f * (2 - f)`).
pub const WGS84_E2: f64 = WGS84_F * (2.0 - WGS84_F);
/// WGS84 second eccentricity squared (`(a^2 - b^2) / b^2`).
pub const WGS84_EP2: f64 = (WGS84_A * WGS84_A - WGS84_B * WGS84_B) / (WGS84_B * WGS84_B);

/// Errors returned by geodetic coordinate validation and frame conversions.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GeodeticError {
    NonFiniteInput,
    InvalidLatitude,
    InvalidLongitude,
    InvalidAltitude,
    ZeroEcefOrigin,
    InvalidConfig(&'static str),
    ConvergenceFailed,
}

/// Geodetic coordinates on the WGS84 ellipsoid (`lat_deg`, `lon_deg`, `alt_m`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LlaPoint {
    pub lat_deg: f64,
    pub lon_deg: f64,
    pub alt_m: f64,
}
