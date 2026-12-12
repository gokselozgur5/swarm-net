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

/// Computes the UTM zone number (1..=60) including Norway/Svalbard exceptions.
pub fn compute_utm_zone(lat_deg: f64, lon_deg: f64) -> u8 {
    let raw = ((lon_deg + 180.0) / 6.0).floor() as i32;
    let mut zone = if raw >= 60 { 60 } else { raw + 1 };
    if (56.0..64.0).contains(&lat_deg) && (3.0..12.0).contains(&lon_deg) {
        zone = 32;
    } else if (72.0..=84.0).contains(&lat_deg) && (0.0..42.0).contains(&lon_deg) {
        zone = match lon_deg {
            x if x < 9.0 => 31,
            x if x < 21.0 => 33,
            x if x < 33.0 => 35,
            _ => 37,
        };
    }
    zone as u8
}

/// Projects WGS84 geodetic coordinates (degrees) to UTM easting, northing, and convergence.
pub fn project_to_utm(lat_deg: f64, lon_deg: f64) -> Result<UtmProjection, UtmZoneError> {
    validate_lat_lon(lat_deg, lon_deg)?;
    let zone = compute_utm_zone(lat_deg, lon_deg);
    let lon0_deg = (zone as f64 - 1.0) * 6.0 - 180.0 + 3.0;
    let (lat, d_lon) = (lat_deg.to_radians(), (lon_deg - lon0_deg).to_radians());
    let (a, f, k0) = (6_378_137.0_f64, 1.0 / 298.257_223_563, 0.9996);
    let e2 = f * (2.0 - f);
    let ep2 = e2 / (1.0 - e2);
    let (sin_lat, cos_lat, tan_lat) = (lat.sin(), lat.cos(), lat.tan());
    let n = a / (1.0 - e2 * sin_lat * sin_lat).sqrt();
    let (t, c, a_term) = (tan_lat * tan_lat, ep2 * cos_lat * cos_lat, cos_lat * d_lon);
    let m = a
        * ((1.0 - e2 / 4.0 - 3.0 * e2 * e2 / 64.0 - 5.0 * e2.powi(3) / 256.0) * lat
            - (3.0 * e2 / 8.0 + 3.0 * e2 * e2 / 32.0 + 45.0 * e2.powi(3) / 1024.0)
                * (2.0 * lat).sin()
            + (15.0 * e2 * e2 / 256.0 + 45.0 * e2.powi(3) / 1024.0) * (4.0 * lat).sin()
            - (35.0 * e2.powi(3) / 3072.0) * (6.0 * lat).sin());
    let easting = 500_000.0
        + k0 * n
            * (a_term
                + (1.0 - t + c) * a_term.powi(3) / 6.0
                + (5.0 - 18.0 * t + t * t + 72.0 * c - 58.0 * ep2) * a_term.powi(5) / 120.0);
    let raw_northing = k0
        * (m + n
            * tan_lat
            * (a_term * a_term / 2.0
                + (5.0 - t + 9.0 * c + 4.0 * c * c) * a_term.powi(4) / 24.0
                + (61.0 - 58.0 * t + t * t + 600.0 * c - 330.0 * ep2) * a_term.powi(6) / 720.0));
    let (hemisphere, northing) = if lat_deg < 0.0 {
        ('S', raw_northing + 10_000_000.0)
    } else {
        ('N', raw_northing)
    };
    let convergence_rad = (tan_lat * a_term / cos_lat).atan();
    Ok(UtmProjection {
        zone,
        hemisphere,
        easting,
        northing,
        convergence_rad,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_equator_central_meridian() {
        let p = project_to_utm(0.0, 3.0).unwrap();
        assert_eq!(p.zone, 31);
        assert_eq!(p.hemisphere, 'N');
        assert!((p.easting - 500_000.0).abs() < 1e-6);
        assert!(p.northing.abs() < 1e-6);
        assert!(p.convergence_rad.abs() < 1e-12);
    }

    #[test]
    fn test_southern_hemisphere_and_exceptions() {
        let sydney = project_to_utm(-33.8688, 151.2093).unwrap();
        assert_eq!(sydney.zone, 56);
        assert_eq!(sydney.hemisphere, 'S');
        assert!((sydney.easting - 334_369.0).abs() < 20.0);
        assert!((sydney.northing - 6_250_948.0).abs() < 20.0);
        assert_eq!(compute_utm_zone(60.0, 4.0), 32);
        assert_eq!(compute_utm_zone(75.0, 15.0), 33);
    }

    #[test]
    fn test_guards() {
        assert_eq!(
            project_to_utm(f64::NAN, 0.0),
            Err(UtmZoneError::NonFiniteCoordinate)
        );
        assert_eq!(
            project_to_utm(0.0, f64::INFINITY),
            Err(UtmZoneError::NonFiniteCoordinate)
        );
        assert_eq!(
            project_to_utm(84.1, 0.0),
            Err(UtmZoneError::PolarLatitudeOutOfBounds)
        );
        assert_eq!(
            project_to_utm(-80.1, 0.0),
            Err(UtmZoneError::PolarLatitudeOutOfBounds)
        );
        assert_eq!(
            project_to_utm(0.0, 180.1),
            Err(UtmZoneError::LongitudeOutOfBounds)
        );
    }

    #[test]
    fn test_longitude_180_is_zone_60() {
        assert_eq!(compute_utm_zone(0.0, 180.0), 60);
        let p = project_to_utm(0.0, 180.0).unwrap();
        assert_eq!(p.zone, 60);
        assert!((p.easting - 833_978.556_820_668_2).abs() < 1e-6);
        assert!(p.northing.abs() < 1e-6);
        assert_eq!(compute_utm_zone(0.0, -180.0), 1);
    }
}
