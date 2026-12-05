//! WGS84 geodetic (LLA), ECEF, and local tangent ENU frame conversions.

use crate::vec3::Vec3;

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

const MIN_ALT_M: f64 = -100_000.0;
const MAX_ALT_M: f64 = 100_000_000.0;

impl LlaPoint {
    /// Creates and validates a WGS84 geodetic point.
    pub fn new(lat_deg: f64, lon_deg: f64, alt_m: f64) -> Result<Self, GeodeticError> {
        let pt = Self { lat_deg, lon_deg, alt_m };
        pt.validate()?;
        Ok(pt)
    }

    /// Validates latitude `[-90, 90]`, longitude `[-180, 180]`, and altitude bounds.
    pub fn validate(&self) -> Result<(), GeodeticError> {
        ensure_finite3(self.lat_deg, self.lon_deg, self.alt_m)?;
        if !(-90.0..=90.0).contains(&self.lat_deg) {
            return Err(GeodeticError::InvalidLatitude);
        }
        if !(-180.0..=180.0).contains(&self.lon_deg) {
            return Err(GeodeticError::InvalidLongitude);
        }
        if !(MIN_ALT_M..=MAX_ALT_M).contains(&self.alt_m) {
            return Err(GeodeticError::InvalidAltitude);
        }
        Ok(())
    }
}

/// Wraps longitude in degrees into `[-180.0, 180.0]`.
pub fn wrap_lon_deg(lon_deg: f64) -> f64 {
    let wrapped = (lon_deg + 180.0).rem_euclid(360.0) - 180.0;
    if wrapped == -180.0 && lon_deg > 0.0 { 180.0 } else { wrapped }
}

fn ensure_finite3(a: f64, b: f64, c: f64) -> Result<(), GeodeticError> {
    if !a.is_finite() || !b.is_finite() || !c.is_finite() {
        return Err(GeodeticError::NonFiniteInput);
    }
    Ok(())
}

/// Earth-Centered, Earth-Fixed Cartesian coordinates in meters.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EcefPoint {
    pub x_m: f64,
    pub y_m: f64,
    pub z_m: f64,
}

impl EcefPoint {
    /// Creates and validates finite ECEF coordinates.
    pub fn new(x_m: f64, y_m: f64, z_m: f64) -> Result<Self, GeodeticError> {
        let pt = Self { x_m, y_m, z_m };
        pt.validate()?;
        Ok(pt)
    }

    /// Validates that all ECEF components are finite.
    pub fn validate(&self) -> Result<(), GeodeticError> {
        ensure_finite3(self.x_m, self.y_m, self.z_m)
    }

    /// Converts ECEF coordinates into a `Vec3`.
    pub fn to_vec3(self) -> Vec3 {
        Vec3::new(self.x_m, self.y_m, self.z_m)
    }
}

/// Local East-North-Up tangent plane coordinates in meters.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EnuPoint {
    pub east_m: f64,
    pub north_m: f64,
    pub up_m: f64,
}

impl EnuPoint {
    /// Creates and validates finite local ENU coordinates.
    pub fn new(east_m: f64, north_m: f64, up_m: f64) -> Result<Self, GeodeticError> {
        let pt = Self { east_m, north_m, up_m };
        pt.validate()?;
        Ok(pt)
    }

    /// Validates that all ENU components are finite.
    pub fn validate(&self) -> Result<(), GeodeticError> {
        ensure_finite3(self.east_m, self.north_m, self.up_m)
    }

    /// Returns horizontal ground range `hypot(east_m, north_m)` in meters.
    pub fn horizontal_distance_m(self) -> f64 {
        self.east_m.hypot(self.north_m)
    }

    /// Returns 3D slant range in meters.
    pub fn slant_range_m(self) -> f64 {
        self.to_vec3().norm()
    }

    /// Converts local ENU coordinates into a `Vec3`.
    pub fn to_vec3(self) -> Vec3 {
        Vec3::new(self.east_m, self.north_m, self.up_m)
    }
}

/// Iterative solver configuration for ECEF-to-LLA conversion.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EcefToLlaConfig {
    pub max_iterations: usize,
    pub lat_tolerance_rad: f64,
    pub alt_tolerance_m: f64,
}

impl Default for EcefToLlaConfig {
    fn default() -> Self {
        Self { max_iterations: 24, lat_tolerance_rad: 1e-13, alt_tolerance_m: 1e-6 }
    }
}

impl EcefToLlaConfig {
    /// Validates iteration count and convergence tolerances.
    pub fn validate(&self) -> Result<(), GeodeticError> {
        if self.max_iterations == 0 {
            return Err(GeodeticError::InvalidConfig("max_iterations must be > 0"));
        }
        if !self.lat_tolerance_rad.is_finite() || self.lat_tolerance_rad <= 0.0 {
            return Err(GeodeticError::InvalidConfig("lat_tolerance_rad must be > 0"));
        }
        if !self.alt_tolerance_m.is_finite() || self.alt_tolerance_m <= 0.0 {
            return Err(GeodeticError::InvalidConfig("alt_tolerance_m must be > 0"));
        }
        Ok(())
    }
}

fn prime_vertical_radius_m(sin_lat: f64) -> f64 {
    WGS84_A / (1.0 - WGS84_E2 * sin_lat * sin_lat).sqrt()
}

/// Converts WGS84 geodetic LLA coordinates into ECEF Cartesian meters.
pub fn lla_to_ecef(lla: LlaPoint) -> Result<EcefPoint, GeodeticError> {
    lla.validate()?;
    let (sin_lat, cos_lat) = lla.lat_deg.to_radians().sin_cos();
    let (sin_lon, cos_lon) = lla.lon_deg.to_radians().sin_cos();
    let n = prime_vertical_radius_m(sin_lat);
    let r_xy = (n + lla.alt_m) * cos_lat;
    Ok(EcefPoint {
        x_m: r_xy * cos_lon,
        y_m: r_xy * sin_lon,
        z_m: (n * (1.0 - WGS84_E2) + lla.alt_m) * sin_lat,
    })
}
