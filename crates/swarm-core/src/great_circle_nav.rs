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

/// Returns the great-circle Haversine distance in meters between `a` and `b`.
pub fn haversine_distance_m(a: GeoPoint, b: GeoPoint, radius_m: f64) -> Result<f64, NavError> {
    let r = validate_radius(radius_m)?;
    let (lat1, lon1) = (a.lat_deg.to_radians(), a.lon_deg.to_radians());
    let (lat2, lon2) = (b.lat_deg.to_radians(), b.lon_deg.to_radians());
    let dlat = lat2 - lat1;
    let dlon = lon2 - lon1;
    let h = (dlat * 0.5).sin().powi(2) + lat1.cos() * lat2.cos() * (dlon * 0.5).sin().powi(2);
    Ok(2.0 * r * h.clamp(0.0, 1.0).sqrt().asin())
}

/// Returns the initial forward bearing in degrees `[0, 360)` from `a` to `b`.
pub fn initial_bearing_deg(a: GeoPoint, b: GeoPoint) -> f64 {
    let (lat1, lon1) = (a.lat_deg.to_radians(), a.lon_deg.to_radians());
    let (lat2, lon2) = (b.lat_deg.to_radians(), b.lon_deg.to_radians());
    let dlon = lon2 - lon1;
    let y = dlon.sin() * lat2.cos();
    let x = lat1.cos() * lat2.sin() - lat1.sin() * lat2.cos() * dlon.cos();
    (y.atan2(x).to_degrees() + 360.0) % 360.0
}

/// Returns the final forward bearing in degrees `[0, 360)` arriving at `b` from `a`.
pub fn final_bearing_deg(a: GeoPoint, b: GeoPoint) -> f64 {
    (initial_bearing_deg(b, a) + 180.0) % 360.0
}

/// Projects a destination [`GeoPoint`] from `start` along `bearing_deg` for `distance_m`.
pub fn destination_point(
    start: GeoPoint,
    bearing_deg: f64,
    distance_m: f64,
    radius_m: f64,
) -> Result<GeoPoint, NavError> {
    if !bearing_deg.is_finite() || !distance_m.is_finite() {
        return Err(NavError::NonFiniteInput);
    }
    let r = validate_radius(radius_m)?;
    let lat1 = start.lat_deg.to_radians();
    let lon1 = start.lon_deg.to_radians();
    let brng = bearing_deg.to_radians();
    let ang = distance_m / r;
    let lat2 = (lat1.sin() * ang.cos() + lat1.cos() * ang.sin() * brng.cos())
        .clamp(-1.0, 1.0)
        .asin();
    let lon2 =
        lon1 + (brng.sin() * ang.sin() * lat1.cos()).atan2(ang.cos() - lat1.sin() * lat2.sin());
    let lon_deg = ((lon2.to_degrees() + 540.0) % 360.0) - 180.0;
    GeoPoint::new(lat2.to_degrees(), lon_deg)
}

/// Returns signed cross-track distance in meters of `point` from the great-circle path `start` -> `end`.
pub fn cross_track_distance_m(
    start: GeoPoint,
    end: GeoPoint,
    point: GeoPoint,
    radius_m: f64,
) -> Result<f64, NavError> {
    let r = validate_radius(radius_m)?;
    let d13 = haversine_distance_m(start, point, r)? / r;
    let theta13 = initial_bearing_deg(start, point).to_radians();
    let theta12 = initial_bearing_deg(start, end).to_radians();
    Ok((d13.sin() * (theta13 - theta12).sin())
        .clamp(-1.0, 1.0)
        .asin()
        * r)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_invalid_inputs() {
        assert_eq!(GeoPoint::new(f64::NAN, 0.0), Err(NavError::NonFiniteInput));
        assert_eq!(GeoPoint::new(91.0, 0.0), Err(NavError::LatitudeOutOfRange));
        assert_eq!(
            GeoPoint::new(0.0, -181.0),
            Err(NavError::LongitudeOutOfRange)
        );
        let p = GeoPoint::new(0.0, 0.0).unwrap();
        assert_eq!(
            haversine_distance_m(p, p, 0.0),
            Err(NavError::InvalidRadius)
        );
    }

    #[test]
    fn haversine_and_bearings_known_points() {
        let a = GeoPoint::new(0.0, 0.0).unwrap();
        let b = GeoPoint::new(0.0, 1.0).unwrap();
        let d = haversine_distance_m(a, b, EARTH_RADIUS_M).unwrap();
        assert!((d - 111_195.0).abs() < 100.0);
        assert!((initial_bearing_deg(a, b) - 90.0).abs() < 1e-6);
        assert!((final_bearing_deg(a, b) - 90.0).abs() < 1e-6);
    }

    #[test]
    fn destination_and_cross_track_roundtrip() {
        let start = GeoPoint::new(37.7749, -122.4194).unwrap();
        let dest = destination_point(start, 45.0, 10_000.0, EARTH_RADIUS_M).unwrap();
        let dist = haversine_distance_m(start, dest, EARTH_RADIUS_M).unwrap();
        assert!((dist - 10_000.0).abs() < 1e-3);
        let xtd = cross_track_distance_m(start, dest, dest, EARTH_RADIUS_M).unwrap();
        assert!(xtd.abs() < 1e-3);
    }
}
