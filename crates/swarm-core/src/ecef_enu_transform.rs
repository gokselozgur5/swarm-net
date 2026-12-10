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

fn check_finite3(a: f64, b: f64, c: f64) -> Result<(), CoordError> {
    if !a.is_finite() || !b.is_finite() || !c.is_finite() {
        return Err(CoordError::NonFiniteInput);
    }
    Ok(())
}

/// Converts WGS84 geodetic coordinates to ECEF coordinates in meters.
pub fn geodetic_to_ecef(c: &GeodeticCoord) -> Result<EcefCoord, CoordError> {
    validate_geodetic(c)?;
    let (lat, lon) = (c.lat_deg.to_radians(), c.lon_deg.to_radians());
    let (sin_lat, cos_lat) = lat.sin_cos();
    let (sin_lon, cos_lon) = lon.sin_cos();
    let n = WGS84_A / (1.0 - WGS84_E2 * sin_lat * sin_lat).sqrt();
    Ok(EcefCoord {
        x_m: (n + c.alt_m) * cos_lat * cos_lon,
        y_m: (n + c.alt_m) * cos_lat * sin_lon,
        z_m: (n * (1.0 - WGS84_E2) + c.alt_m) * sin_lat,
    })
}

/// Converts ECEF coordinates in meters to WGS84 geodetic coordinates.
pub fn ecef_to_geodetic(e: &EcefCoord) -> Result<GeodeticCoord, CoordError> {
    check_finite3(e.x_m, e.y_m, e.z_m)?;
    let b = WGS84_A * (1.0 - WGS84_F);
    let ep2 = (WGS84_A * WGS84_A - b * b) / (b * b);
    let p = e.x_m.hypot(e.y_m);
    let theta = (e.z_m * WGS84_A).atan2(p * b);
    let (st, ct) = theta.sin_cos();
    let lat = (e.z_m + ep2 * b * st * st * st).atan2(p - WGS84_E2 * WGS84_A * ct * ct * ct);
    let lon = e.y_m.atan2(e.x_m);
    let sin_lat = lat.sin();
    let n = WGS84_A / (1.0 - WGS84_E2 * sin_lat * sin_lat).sqrt();
    let alt = if lat.cos().abs() > 1e-10 {
        p / lat.cos() - n
    } else {
        e.z_m.abs() - b
    };
    Ok(GeodeticCoord {
        lat_deg: lat.to_degrees(),
        lon_deg: lon.to_degrees(),
        alt_m: alt,
    })
}

/// Converts ECEF target coordinates to local ENU relative to a geodetic origin.
pub fn ecef_to_enu(target: &EcefCoord, origin: &GeodeticCoord) -> Result<EnuCoord, CoordError> {
    check_finite3(target.x_m, target.y_m, target.z_m)?;
    let orig_ecef = geodetic_to_ecef(origin)?;
    let (dx, dy, dz) = (
        target.x_m - orig_ecef.x_m,
        target.y_m - orig_ecef.y_m,
        target.z_m - orig_ecef.z_m,
    );
    let (slat, clat) = origin.lat_deg.to_radians().sin_cos();
    let (slon, clon) = origin.lon_deg.to_radians().sin_cos();
    Ok(EnuCoord {
        east_m: -slon * dx + clon * dy,
        north_m: -slat * clon * dx - slat * slon * dy + clat * dz,
        up_m: clat * clon * dx + clat * slon * dy + slat * dz,
    })
}

/// Converts local ENU coordinates relative to a geodetic origin back to ECEF.
pub fn enu_to_ecef(enu: &EnuCoord, origin: &GeodeticCoord) -> Result<EcefCoord, CoordError> {
    check_finite3(enu.east_m, enu.north_m, enu.up_m)?;
    let orig_ecef = geodetic_to_ecef(origin)?;
    let (slat, clat) = origin.lat_deg.to_radians().sin_cos();
    let (slon, clon) = origin.lon_deg.to_radians().sin_cos();
    let (e, n, u) = (enu.east_m, enu.north_m, enu.up_m);
    Ok(EcefCoord {
        x_m: orig_ecef.x_m - slon * e - slat * clon * n + clat * clon * u,
        y_m: orig_ecef.y_m + clon * e - slat * slon * n + clat * slon * u,
        z_m: orig_ecef.z_m + clat * n + slat * u,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn geodetic_ecef_roundtrip() {
        let pts = [
            GeodeticCoord {
                lat_deg: 0.0,
                lon_deg: 0.0,
                alt_m: 0.0,
            },
            GeodeticCoord {
                lat_deg: 41.0082,
                lon_deg: 28.9784,
                alt_m: 120.0,
            },
            GeodeticCoord {
                lat_deg: -33.8688,
                lon_deg: -151.2093,
                alt_m: 50.0,
            },
            GeodeticCoord {
                lat_deg: 90.0,
                lon_deg: 0.0,
                alt_m: 500.0,
            },
        ];
        for p in pts {
            let ecef = geodetic_to_ecef(&p).unwrap();
            let back = ecef_to_geodetic(&ecef).unwrap();
            assert!((back.lat_deg - p.lat_deg).abs() < 1e-9);
            if p.lat_deg.abs() < 89.9 {
                assert!((back.lon_deg - p.lon_deg).abs() < 1e-9);
            }
            assert!((back.alt_m - p.alt_m).abs() < 1e-6);
        }
    }

    #[test]
    fn ecef_enu_roundtrip() {
        let origin = GeodeticCoord {
            lat_deg: 39.9208,
            lon_deg: 32.8541,
            alt_m: 850.0,
        };
        let enu = EnuCoord {
            east_m: 125.5,
            north_m: -42.3,
            up_m: 18.7,
        };
        let ecef = enu_to_ecef(&enu, &origin).unwrap();
        let back = ecef_to_enu(&ecef, &origin).unwrap();
        assert!((back.east_m - enu.east_m).abs() < 1e-9);
        assert!((back.north_m - enu.north_m).abs() < 1e-9);
        assert!((back.up_m - enu.up_m).abs() < 1e-9);
    }

    #[test]
    fn validation_rejects_invalid_inputs() {
        let nan_geo = GeodeticCoord {
            lat_deg: f64::NAN,
            lon_deg: 0.0,
            alt_m: 0.0,
        };
        assert_eq!(geodetic_to_ecef(&nan_geo), Err(CoordError::NonFiniteInput));
        let bad_lat = GeodeticCoord {
            lat_deg: 91.0,
            lon_deg: 0.0,
            alt_m: 0.0,
        };
        assert_eq!(
            geodetic_to_ecef(&bad_lat),
            Err(CoordError::LatitudeOutOfRange)
        );
        let bad_lon = GeodeticCoord {
            lat_deg: 0.0,
            lon_deg: -181.0,
            alt_m: 0.0,
        };
        assert_eq!(
            geodetic_to_ecef(&bad_lon),
            Err(CoordError::LongitudeOutOfRange)
        );
    }
}
