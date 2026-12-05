//! Celestial sun-compass True North heading estimator from lat/lon, UTC time, and sun vector.

use crate::vec3::Vec3;
use std::f64::consts::{FRAC_PI_2, PI, TAU};

/// Errors returned by solar ephemeris and sun-compass heading estimation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SunHeadingError {
    NonFiniteInput,
    InvalidLatitude,
    InvalidLongitude,
    InvalidTimestamp(&'static str),
    InvalidElevation,
    InvalidConfig(&'static str),
    SunTooLow,
    SunNearZenith,
    ElevationMismatch,
    DegenerateVector,
    NoObservations,
}

/// Geographic coordinates in decimal degrees.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GeoLocation {
    pub lat_deg: f64,
    pub lon_deg: f64,
}

/// Civil UTC date and time components.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct UtcTimestamp {
    pub year: i32,
    pub month: u8,
    pub day: u8,
    pub hour: u8,
    pub minute: u8,
    pub second: f64,
}
