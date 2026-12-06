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
        let pt = Self {
            lat_deg,
            lon_deg,
            alt_m,
        };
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
    if wrapped == -180.0 && lon_deg > 0.0 {
        180.0
    } else {
        wrapped
    }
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
        let pt = Self {
            east_m,
            north_m,
            up_m,
        };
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
        Self {
            max_iterations: 24,
            lat_tolerance_rad: 1e-13,
            alt_tolerance_m: 1e-6,
        }
    }
}

impl EcefToLlaConfig {
    /// Validates iteration count and convergence tolerances.
    pub fn validate(&self) -> Result<(), GeodeticError> {
        if self.max_iterations == 0 {
            return Err(GeodeticError::InvalidConfig("max_iterations must be > 0"));
        }
        if !self.lat_tolerance_rad.is_finite() || self.lat_tolerance_rad <= 0.0 {
            return Err(GeodeticError::InvalidConfig(
                "lat_tolerance_rad must be > 0",
            ));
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

fn altitude_from_p_z(p: f64, z_m: f64, sin_lat: f64, cos_lat: f64, n_m: f64) -> f64 {
    if cos_lat.abs() >= sin_lat.abs() {
        p / cos_lat - n_m
    } else {
        z_m / sin_lat - n_m * (1.0 - WGS84_E2)
    }
}

/// Converts ECEF meters to WGS84 geodetic LLA using default solver tolerances.
pub fn ecef_to_lla(ecef: EcefPoint) -> Result<LlaPoint, GeodeticError> {
    ecef_to_lla_with_config(ecef, &EcefToLlaConfig::default())
}

/// Iteratively converts ECEF meters to WGS84 geodetic LLA coordinates.
pub fn ecef_to_lla_with_config(
    ecef: EcefPoint,
    cfg: &EcefToLlaConfig,
) -> Result<LlaPoint, GeodeticError> {
    ecef.validate()?;
    cfg.validate()?;
    let p = ecef.x_m.hypot(ecef.y_m);
    if p.hypot(ecef.z_m) < 1e-9 {
        return Err(GeodeticError::ZeroEcefOrigin);
    }
    if p < 1e-12 {
        let lat = if ecef.z_m >= 0.0 { 90.0 } else { -90.0 };
        return LlaPoint::new(lat, 0.0, ecef.z_m.abs() - WGS84_B);
    }
    let lon_deg = wrap_lon_deg(ecef.y_m.atan2(ecef.x_m).to_degrees());
    let mut lat = ecef.z_m.atan2(p * (1.0 - WGS84_E2));
    let mut alt = 0.0;
    for iter in 0..cfg.max_iterations {
        let (sin_lat, cos_lat) = lat.sin_cos();
        let n = prime_vertical_radius_m(sin_lat);
        let next_alt = altitude_from_p_z(p, ecef.z_m, sin_lat, cos_lat, n);
        let next_lat = (ecef.z_m + WGS84_E2 * n * sin_lat).atan2(p);
        let converged = (next_lat - lat).abs() <= cfg.lat_tolerance_rad
            && (next_alt - alt).abs() <= cfg.alt_tolerance_m;
        if iter > 0 && converged {
            return LlaPoint::new(next_lat.to_degrees(), lon_deg, next_alt);
        }
        lat = next_lat;
        alt = next_alt;
    }
    Err(GeodeticError::ConvergenceFailed)
}

/// Precomputed local East-North-Up tangent frame anchored at a WGS84 origin.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LocalTangentFrame {
    origin: LlaPoint,
    origin_ecef: EcefPoint,
    sin_lat: f64,
    cos_lat: f64,
    sin_lon: f64,
    cos_lon: f64,
}

impl LocalTangentFrame {
    /// Constructs a tangent frame anchored at `origin`.
    pub fn new(origin: LlaPoint) -> Result<Self, GeodeticError> {
        let origin_ecef = lla_to_ecef(origin)?;
        let (sin_lat, cos_lat) = origin.lat_deg.to_radians().sin_cos();
        let (sin_lon, cos_lon) = origin.lon_deg.to_radians().sin_cos();
        Ok(Self {
            origin,
            origin_ecef,
            sin_lat,
            cos_lat,
            sin_lon,
            cos_lon,
        })
    }

    /// Returns the geodetic origin of this tangent frame.
    pub fn origin(&self) -> LlaPoint {
        self.origin
    }

    /// Returns the precomputed ECEF coordinates of the frame origin.
    pub fn origin_ecef(&self) -> EcefPoint {
        self.origin_ecef
    }

    /// Projects an ECEF point into local East-North-Up meters.
    pub fn ecef_to_enu(&self, target: EcefPoint) -> Result<EnuPoint, GeodeticError> {
        target.validate()?;
        let dx = target.x_m - self.origin_ecef.x_m;
        let dy = target.y_m - self.origin_ecef.y_m;
        let dz = target.z_m - self.origin_ecef.z_m;
        let t = self.cos_lon * dx + self.sin_lon * dy;
        Ok(EnuPoint {
            east_m: -self.sin_lon * dx + self.cos_lon * dy,
            north_m: -self.sin_lat * t + self.cos_lat * dz,
            up_m: self.cos_lat * t + self.sin_lat * dz,
        })
    }

    /// Converts local East-North-Up meters into ECEF coordinates.
    pub fn enu_to_ecef(&self, enu: EnuPoint) -> Result<EcefPoint, GeodeticError> {
        enu.validate()?;
        let t = -self.sin_lat * enu.north_m + self.cos_lat * enu.up_m;
        Ok(EcefPoint {
            x_m: self.origin_ecef.x_m - self.sin_lon * enu.east_m + self.cos_lon * t,
            y_m: self.origin_ecef.y_m + self.cos_lon * enu.east_m + self.sin_lon * t,
            z_m: self.origin_ecef.z_m + self.cos_lat * enu.north_m + self.sin_lat * enu.up_m,
        })
    }

    /// Projects a geodetic LLA target into this local ENU frame.
    pub fn lla_to_enu(&self, target: LlaPoint) -> Result<EnuPoint, GeodeticError> {
        self.ecef_to_enu(lla_to_ecef(target)?)
    }

    /// Converts a local ENU point into WGS84 geodetic LLA coordinates.
    pub fn enu_to_lla(&self, enu: EnuPoint) -> Result<LlaPoint, GeodeticError> {
        ecef_to_lla(self.enu_to_ecef(enu)?)
    }

    /// Converts a local ENU point into WGS84 LLA with custom solver config.
    pub fn enu_to_lla_with_config(
        &self,
        enu: EnuPoint,
        cfg: &EcefToLlaConfig,
    ) -> Result<LlaPoint, GeodeticError> {
        ecef_to_lla_with_config(self.enu_to_ecef(enu)?, cfg)
    }
}

/// Projects an ECEF point into local ENU meters around `origin`.
pub fn ecef_to_enu(target: EcefPoint, origin: LlaPoint) -> Result<EnuPoint, GeodeticError> {
    LocalTangentFrame::new(origin)?.ecef_to_enu(target)
}

/// Converts local ENU meters around `origin` into ECEF coordinates.
pub fn enu_to_ecef(enu: EnuPoint, origin: LlaPoint) -> Result<EcefPoint, GeodeticError> {
    LocalTangentFrame::new(origin)?.enu_to_ecef(enu)
}

/// Projects a WGS84 geodetic target into local ENU meters around `origin`.
pub fn lla_to_enu(target: LlaPoint, origin: LlaPoint) -> Result<EnuPoint, GeodeticError> {
    LocalTangentFrame::new(origin)?.lla_to_enu(target)
}

/// Converts local ENU meters around `origin` into WGS84 geodetic LLA.
pub fn enu_to_lla(enu: EnuPoint, origin: LlaPoint) -> Result<LlaPoint, GeodeticError> {
    LocalTangentFrame::new(origin)?.enu_to_lla(enu)
}

/// Converts local ENU meters around `origin` into WGS84 LLA with custom solver config.
pub fn enu_to_lla_with_config(
    enu: EnuPoint,
    origin: LlaPoint,
    cfg: &EcefToLlaConfig,
) -> Result<LlaPoint, GeodeticError> {
    LocalTangentFrame::new(origin)?.enu_to_lla_with_config(enu, cfg)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn validation_rejects_bad_inputs() {
        assert_eq!(
            LlaPoint::new(f64::NAN, 0.0, 0.0),
            Err(GeodeticError::NonFiniteInput)
        );
        assert_eq!(
            LlaPoint::new(91.0, 0.0, 0.0),
            Err(GeodeticError::InvalidLatitude)
        );
        assert_eq!(
            LlaPoint::new(0.0, -181.0, 0.0),
            Err(GeodeticError::InvalidLongitude)
        );
        assert_eq!(
            LlaPoint::new(0.0, 0.0, -200_000.0),
            Err(GeodeticError::InvalidAltitude)
        );
        assert_eq!(
            EcefPoint::new(0.0, f64::INFINITY, 0.0),
            Err(GeodeticError::NonFiniteInput)
        );
        assert_eq!(
            ecef_to_lla(EcefPoint {
                x_m: 0.0,
                y_m: 0.0,
                z_m: 0.0
            }),
            Err(GeodeticError::ZeroEcefOrigin)
        );
    }

    #[test]
    fn lla_ecef_equator_and_poles() {
        let eq0 = lla_to_ecef(LlaPoint::new(0.0, 0.0, 0.0).unwrap()).unwrap();
        assert!((eq0.x_m - WGS84_A).abs() < 1e-9 && eq0.y_m.abs() < 1e-9 && eq0.z_m.abs() < 1e-9);
        let eq90 = lla_to_ecef(LlaPoint::new(0.0, 90.0, 0.0).unwrap()).unwrap();
        assert!(eq90.x_m.abs() < 1e-8 && (eq90.y_m - WGS84_A).abs() < 1e-9);
        let np = ecef_to_lla(EcefPoint {
            x_m: 0.0,
            y_m: 0.0,
            z_m: WGS84_B + 500.0,
        })
        .unwrap();
        assert!((np.lat_deg - 90.0).abs() < 1e-12 && (np.alt_m - 500.0).abs() < 1e-9);
    }

    #[test]
    fn lla_ecef_round_trip_diverse_points() {
        let samples = [
            (39.92077, 32.85411, 850.0),
            (-33.8688, 151.2093, 42.5),
            (78.2232, -15.6267, -120.0),
            (12.345, -179.999, 410_000.0),
        ];
        for (lat, lon, alt) in samples {
            let lla = LlaPoint::new(lat, lon, alt).unwrap();
            let back = ecef_to_lla(lla_to_ecef(lla).unwrap()).unwrap();
            assert!((back.lat_deg - lat).abs() < 1e-10);
            assert!((back.lon_deg - lon).abs() < 1e-10);
            assert!((back.alt_m - alt).abs() < 1e-5);
        }
    }

    #[test]
    fn enu_cardinal_axes_and_distances() {
        let origin = LlaPoint::new(0.0, 0.0, 100.0).unwrap();
        let up = lla_to_enu(LlaPoint::new(0.0, 0.0, 250.0).unwrap(), origin).unwrap();
        assert!(
            up.east_m.abs() < 1e-9 && up.north_m.abs() < 1e-9 && (up.up_m - 150.0).abs() < 1e-8
        );
        let east_pt = enu_to_ecef(EnuPoint::new(300.0, 400.0, 0.0).unwrap(), origin).unwrap();
        let recovered = ecef_to_enu(east_pt, origin).unwrap();
        assert!((recovered.horizontal_distance_m() - 500.0).abs() < 1e-9);
        assert!((recovered.slant_range_m() - 500.0).abs() < 1e-9);
    }

    #[test]
    fn lla_enu_round_trip_and_frame_consistency() {
        let origin = LlaPoint::new(41.0082, 28.9784, 50.0).unwrap();
        let frame = LocalTangentFrame::new(origin).unwrap();
        let enu = EnuPoint::new(1_250.0, -840.0, 320.0).unwrap();
        let target = frame.enu_to_lla(enu).unwrap();
        let back = lla_to_enu(target, origin).unwrap();
        assert!((back.east_m - enu.east_m).abs() < 1e-5);
        assert!((back.north_m - enu.north_m).abs() < 1e-5);
        assert!((back.up_m - enu.up_m).abs() < 1e-5);
        assert_eq!(frame.origin(), origin);
        assert!(
            (frame.origin_ecef().to_vec3().norm() - lla_to_ecef(origin).unwrap().to_vec3().norm())
                .abs()
                < 1e-9
        );
    }

    #[test]
    fn custom_config_and_wrap_lon_behavior() {
        assert_eq!(wrap_lon_deg(181.0), -179.0);
        assert_eq!(wrap_lon_deg(-181.0), 179.0);
        assert_eq!(wrap_lon_deg(180.0), 180.0);
        let cfg_bad = EcefToLlaConfig {
            max_iterations: 0,
            ..EcefToLlaConfig::default()
        };
        assert!(matches!(
            cfg_bad.validate(),
            Err(GeodeticError::InvalidConfig(_))
        ));
        let ecef = lla_to_ecef(LlaPoint::new(45.0, 30.0, 1_000.0).unwrap()).unwrap();
        let cfg_tight = EcefToLlaConfig {
            max_iterations: 1,
            ..EcefToLlaConfig::default()
        };
        assert_eq!(
            ecef_to_lla_with_config(ecef, &cfg_tight),
            Err(GeodeticError::ConvergenceFailed)
        );
    }
}
