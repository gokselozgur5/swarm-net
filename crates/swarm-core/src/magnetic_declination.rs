//! Geomagnetic declination, inclination, and heading conversion primitives.

/// Errors returned by geomagnetic field and heading conversion routines.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DeclinationError {
    NonFiniteInput,
    InvalidLatitude,
    InvalidLongitude,
    InvalidAltitude,
    InvalidYear,
    InvalidConfig(&'static str),
    NearMagneticPole,
}

/// Geodetic query point and epoch for geomagnetic evaluation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GeoMagneticQuery {
    pub lat_deg: f64,
    pub lon_deg: f64,
    pub alt_m: f64,
    pub decimal_year: f64,
}

/// Earth magnetic flux density components in local NED frame (nanotesla).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MagneticFieldVector {
    pub north_nt: f64,
    pub east_nt: f64,
    pub down_nt: f64,
    pub horizontal_nt: f64,
    pub total_nt: f64,
}

/// Estimated geomagnetic declination, inclination, and secular drift.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DeclinationEstimate {
    pub declination_deg: f64,
    pub declination_rad: f64,
    pub inclination_deg: f64,
    pub inclination_rad: f64,
    pub secular_variation_deg_per_yr: f64,
    pub field_nt: MagneticFieldVector,
}
