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

impl GeoLocation {
    /// Validates latitude `[-90, 90]` and longitude `[-180, 180]`.
    pub fn validate(&self) -> Result<(), SunHeadingError> {
        if !self.lat_deg.is_finite() || !self.lon_deg.is_finite() {
            return Err(SunHeadingError::NonFiniteInput);
        }
        if !(-90.0..=90.0).contains(&self.lat_deg) {
            return Err(SunHeadingError::InvalidLatitude);
        }
        if !(-180.0..=180.0).contains(&self.lon_deg) {
            return Err(SunHeadingError::InvalidLongitude);
        }
        Ok(())
    }
}

fn days_in_month(year: i32, month: u8) -> u8 {
    let leap = (year % 4 == 0 && year % 100 != 0) || year % 400 == 0;
    match month {
        1 | 3 | 5 | 7 | 8 | 10 | 12 => 31,
        4 | 6 | 9 | 11 => 30,
        2 => if leap { 29 } else { 28 },
        _ => 0,
    }
}

impl UtcTimestamp {
    /// Validates civil UTC date and time field ranges.
    pub fn validate(&self) -> Result<(), SunHeadingError> {
        if !self.second.is_finite() {
            return Err(SunHeadingError::NonFiniteInput);
        }
        if !(1..=12).contains(&self.month) {
            return Err(SunHeadingError::InvalidTimestamp("month must be 1..=12"));
        }
        let max_day = days_in_month(self.year, self.month);
        if self.day < 1 || self.day > max_day {
            return Err(SunHeadingError::InvalidTimestamp("day out of range for month"));
        }
        if self.hour > 23 || self.minute > 59 || self.second < 0.0 || self.second >= 60.0 {
            return Err(SunHeadingError::InvalidTimestamp("time field out of range"));
        }
        Ok(())
    }
}

impl UtcTimestamp {
    /// Converts validated UTC timestamp into Julian Day (Gregorian calendar).
    pub fn julian_day(&self) -> Result<f64, SunHeadingError> {
        self.validate()?;
        let (mut y, mut m) = (self.year, self.month as i32);
        if m <= 2 {
            y -= 1;
            m += 12;
        }
        let a = y.div_euclid(100);
        let b = 2 - a + a.div_euclid(4);
        let day_frac = self.day as f64
            + (self.hour as f64 + (self.minute as f64 + self.second / 60.0) / 60.0) / 24.0;
        let jd = (365.25 * (y + 4716) as f64).floor()
            + (30.6001 * (m + 1) as f64).floor()
            + day_frac
            + b as f64
            - 1524.5;
        Ok(jd)
    }
}

/// Topocentric solar coordinates in radians.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SunPosition {
    pub azimuth_rad: f64,
    pub elevation_rad: f64,
    pub declination_rad: f64,
    pub hour_angle_rad: f64,
}

/// Observed solar direction in vehicle horizontal body frame (FRD: +X forward, +Y right, +Z down).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SunObservation {
    pub body_azimuth_rad: f64,
    pub body_elevation_rad: f64,
}

/// True North heading estimate and quality metrics derived from solar observation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HeadingEstimate {
    pub heading_rad: f64,
    pub heading_deg: f64,
    pub solar_azimuth_rad: f64,
    pub solar_elevation_rad: f64,
    pub elevation_residual_rad: f64,
    pub estimated_sigma_rad: f64,
    pub confidence: f64,
}
