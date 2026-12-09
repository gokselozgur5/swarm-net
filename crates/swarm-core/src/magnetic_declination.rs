//! Geomagnetic declination, inclination, and heading conversion primitives.

use std::f64::consts::{PI, TAU};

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

/// Configuration for the geomagnetic declination estimator.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DeclinationConfig {
    pub min_horizontal_nt: f64,
    pub local_anomaly_deg: f64,
    pub min_year: f64,
    pub max_year: f64,
}

impl Default for DeclinationConfig {
    fn default() -> Self {
        Self {
            min_horizontal_nt: 1_000.0,
            local_anomaly_deg: 0.0,
            min_year: 2025.0,
            max_year: 2030.0,
        }
    }
}

impl DeclinationConfig {
    /// Validates estimator configuration thresholds and epoch bounds.
    pub fn validate(&self) -> Result<(), DeclinationError> {
        if !self.min_horizontal_nt.is_finite() || self.min_horizontal_nt <= 0.0 {
            return Err(DeclinationError::InvalidConfig(
                "min_horizontal_nt must be > 0",
            ));
        }
        if !self.local_anomaly_deg.is_finite() || !(-45.0..=45.0).contains(&self.local_anomaly_deg)
        {
            return Err(DeclinationError::InvalidConfig(
                "local_anomaly_deg out of range",
            ));
        }
        if !self.min_year.is_finite()
            || !self.max_year.is_finite()
            || self.min_year >= self.max_year
        {
            return Err(DeclinationError::InvalidConfig("invalid year range"));
        }
        Ok(())
    }
}

impl GeoMagneticQuery {
    /// Validates geodetic coordinates, altitude, and decimal year against config bounds.
    pub fn validate(&self, cfg: &DeclinationConfig) -> Result<(), DeclinationError> {
        let coords = [self.lat_deg, self.lon_deg, self.alt_m, self.decimal_year];
        if coords.iter().any(|v| !v.is_finite()) {
            return Err(DeclinationError::NonFiniteInput);
        }
        if !(-90.0..=90.0).contains(&self.lat_deg) {
            return Err(DeclinationError::InvalidLatitude);
        }
        if !(-180.0..=180.0).contains(&self.lon_deg) {
            return Err(DeclinationError::InvalidLongitude);
        }
        if !(-1_000.0..=200_000.0).contains(&self.alt_m) {
            return Err(DeclinationError::InvalidAltitude);
        }
        if !(cfg.min_year..=cfg.max_year).contains(&self.decimal_year) {
            return Err(DeclinationError::InvalidYear);
        }
        Ok(())
    }
}

const WMM_EPOCH_YEAR: f64 = 2025.0;
const WMM_MAX_DEGREE: usize = 12;
const EARTH_MAG_RADIUS_M: f64 = 6_371_200.0;
const WGS84_A_M: f64 = 6_378_137.0;
const WGS84_E2: f64 = 6.694_379_990_141_317e-3;
const WMM2025_COF: &str = include_str!("wmm2025.cof");

#[derive(Debug, Clone, Copy)]
struct GaussCoeff {
    n: usize,
    m: usize,
    g: f64,
    h: f64,
    dg: f64,
    dh: f64,
}

fn wmm2025_coeffs() -> &'static [GaussCoeff] {
    static COEFFS: std::sync::OnceLock<Vec<GaussCoeff>> = std::sync::OnceLock::new();
    COEFFS.get_or_init(|| {
        WMM2025_COF
            .lines()
            .skip(1)
            .filter_map(|line| {
                let mut parts = line.split_whitespace();
                let n: usize = parts.next()?.parse().ok()?;
                let m: usize = parts.next()?.parse().ok()?;
                if n > WMM_MAX_DEGREE || m > n {
                    return None;
                }
                Some(GaussCoeff {
                    n,
                    m,
                    g: parts.next()?.parse().ok()?,
                    h: parts.next()?.parse().ok()?,
                    dg: parts.next()?.parse().ok()?,
                    dh: parts.next()?.parse().ok()?,
                })
            })
            .collect()
    })
}

fn schmidt_legendre(sin_lat: f64, cos_lat: f64) -> ([[f64; 13]; 13], [[f64; 13]; 13]) {
    let mut p = [[0.0; 13]; 13];
    let mut dp = [[0.0; 13]; 13];
    p[0][0] = 1.0;
    p[1][0] = sin_lat;
    dp[1][0] = cos_lat;
    p[1][1] = cos_lat;
    dp[1][1] = -sin_lat;
    for n in 2..=WMM_MAX_DEGREE {
        let diag = (1.0 - 0.5 / n as f64).sqrt();
        p[n][n] = diag * cos_lat * p[n - 1][n - 1];
        dp[n][n] = diag * (cos_lat * dp[n - 1][n - 1] - sin_lat * p[n - 1][n - 1]);
        for m in 0..n {
            let denom = ((n * n - m * m) as f64).sqrt();
            let c1 = (2 * n - 1) as f64 / denom;
            let c2 = if n - 1 > m {
                (((n - 1) * (n - 1) - m * m) as f64).sqrt() / denom
            } else {
                0.0
            };
            p[n][m] = c1 * sin_lat * p[n - 1][m] - c2 * p[n - 2][m];
            dp[n][m] = c1 * (cos_lat * p[n - 1][m] + sin_lat * dp[n - 1][m]) - c2 * dp[n - 2][m];
        }
    }
    (p, dp)
}

/// Computes local NED geomagnetic flux density components in nanotesla.
pub fn compute_ned_field(query: GeoMagneticQuery) -> MagneticFieldVector {
    let lat_rad = query.lat_deg.to_radians();
    let (sin_gd, cos_gd) = lat_rad.sin_cos();
    let rc = WGS84_A_M / (1.0 - WGS84_E2 * sin_gd * sin_gd).sqrt();
    let rho = (rc + query.alt_m) * cos_gd;
    let z_ecef = (rc * (1.0 - WGS84_E2) + query.alt_m) * sin_gd;
    let r = rho.hypot(z_ecef);
    let gc_lat = z_ecef.atan2(rho);
    let (sin_gc, cos_gc) = gc_lat.sin_cos();
    let cos_gc_safe = if cos_gc.abs() < 1e-10 { 1e-10 } else { cos_gc };
    let (p, dp) = schmidt_legendre(sin_gc, cos_gc);
    let lon_rad = query.lon_deg.to_radians();
    let ratio = EARTH_MAG_RADIUS_M / r;
    let dt = query.decimal_year - WMM_EPOCH_YEAR;
    let (mut x_gc, mut y_gc, mut z_gc) = (0.0, 0.0, 0.0);
    for c in wmm2025_coeffs() {
        let scale = ratio.powi(c.n as i32 + 2);
        let g = c.g + c.dg * dt;
        let h = c.h + c.dh * dt;
        let (sin_m, cos_m) = ((c.m as f64) * lon_rad).sin_cos();
        let gh = g * cos_m + h * sin_m;
        x_gc -= scale * gh * dp[c.n][c.m];
        y_gc += scale * (c.m as f64) * (g * sin_m - h * cos_m) * p[c.n][c.m] / cos_gc_safe;
        z_gc -= scale * (c.n as f64 + 1.0) * gh * p[c.n][c.m];
    }
    let (sin_psi, cos_psi) = (gc_lat - lat_rad).sin_cos();
    let x = x_gc * cos_psi - z_gc * sin_psi;
    let y = y_gc;
    let z = x_gc * sin_psi + z_gc * cos_psi;
    let horizontal_nt = x.hypot(y);
    MagneticFieldVector {
        north_nt: x,
        east_nt: y,
        down_nt: z,
        horizontal_nt,
        total_nt: horizontal_nt.hypot(z),
    }
}

/// Wraps an angle in radians into `[0, TAU)`.
pub fn wrap_heading_rad(rad: f64) -> f64 {
    let wrapped = rad.rem_euclid(TAU);
    if wrapped == TAU {
        0.0
    } else {
        wrapped
    }
}

/// Wraps an angle in radians into `[-PI, PI)`.
pub fn wrap_signed_rad(rad: f64) -> f64 {
    let wrapped = (rad + PI).rem_euclid(TAU) - PI;
    if wrapped == PI {
        -PI
    } else {
        wrapped
    }
}

/// Wraps an angle in degrees into `[0, 360)`.
pub fn wrap_heading_deg(deg: f64) -> f64 {
    let wrapped = deg.rem_euclid(360.0);
    if wrapped == 360.0 {
        0.0
    } else {
        wrapped
    }
}

/// Converts magnetic heading to true heading in radians (`true = magnetic + east_declination`).
pub fn magnetic_to_true_rad(magnetic_rad: f64, declination_rad: f64) -> f64 {
    wrap_heading_rad(magnetic_rad + declination_rad)
}

/// Converts true heading to magnetic heading in radians (`magnetic = true - east_declination`).
pub fn true_to_magnetic_rad(true_rad: f64, declination_rad: f64) -> f64 {
    wrap_heading_rad(true_rad - declination_rad)
}

/// Converts magnetic heading to true heading in degrees in `[0, 360)`.
pub fn magnetic_to_true_deg(magnetic_deg: f64, declination_deg: f64) -> f64 {
    wrap_heading_deg(magnetic_deg + declination_deg)
}

/// Converts true heading to magnetic heading in degrees in `[0, 360)`.
pub fn true_to_magnetic_deg(true_deg: f64, declination_deg: f64) -> f64 {
    wrap_heading_deg(true_deg - declination_deg)
}

/// Estimates geomagnetic declination, inclination, and secular variation for a query.
pub fn estimate_declination_with_config(
    query: GeoMagneticQuery,
    cfg: &DeclinationConfig,
) -> Result<DeclinationEstimate, DeclinationError> {
    cfg.validate()?;
    query.validate(cfg)?;
    let field = compute_ned_field(query);
    if field.horizontal_nt < cfg.min_horizontal_nt {
        return Err(DeclinationError::NearMagneticPole);
    }
    let raw_decl = field.east_nt.atan2(field.north_nt);
    let declination_rad = wrap_signed_rad(raw_decl + cfg.local_anomaly_deg.to_radians());
    let inclination_rad = field.down_nt.atan2(field.horizontal_nt);
    let f_prev = compute_ned_field(GeoMagneticQuery {
        decimal_year: query.decimal_year - 0.5,
        ..query
    });
    let f_next = compute_ned_field(GeoMagneticQuery {
        decimal_year: query.decimal_year + 0.5,
        ..query
    });
    let d_prev = f_prev.east_nt.atan2(f_prev.north_nt);
    let d_next = f_next.east_nt.atan2(f_next.north_nt);
    let secular_variation_deg_per_yr = wrap_signed_rad(d_next - d_prev).to_degrees();
    Ok(DeclinationEstimate {
        declination_deg: declination_rad.to_degrees(),
        declination_rad,
        inclination_deg: inclination_rad.to_degrees(),
        inclination_rad,
        secular_variation_deg_per_yr,
        field_nt: field,
    })
}

/// Estimates geomagnetic declination and inclination using default configuration.
pub fn estimate_declination(
    query: GeoMagneticQuery,
) -> Result<DeclinationEstimate, DeclinationError> {
    estimate_declination_with_config(query, &DeclinationConfig::default())
}

/// Configured geomagnetic declination and heading conversion estimator.
#[derive(Debug, Clone, Copy)]
pub struct MagneticDeclinationEstimator {
    config: DeclinationConfig,
}

impl MagneticDeclinationEstimator {
    /// Creates a new estimator after validating its configuration.
    pub fn new(config: DeclinationConfig) -> Result<Self, DeclinationError> {
        config.validate()?;
        Ok(Self { config })
    }

    /// Estimates geomagnetic parameters at the given query point and epoch.
    pub fn estimate(
        &self,
        query: GeoMagneticQuery,
    ) -> Result<DeclinationEstimate, DeclinationError> {
        estimate_declination_with_config(query, &self.config)
    }

    /// Converts a magnetic heading in degrees to true heading at the given location and epoch.
    pub fn magnetic_to_true_deg_at(
        &self,
        magnetic_deg: f64,
        query: GeoMagneticQuery,
    ) -> Result<f64, DeclinationError> {
        if !magnetic_deg.is_finite() {
            return Err(DeclinationError::NonFiniteInput);
        }
        let est = self.estimate(query)?;
        Ok(magnetic_to_true_deg(magnetic_deg, est.declination_deg))
    }

    /// Converts a true heading in degrees to magnetic heading at the given location and epoch.
    pub fn true_to_magnetic_deg_at(
        &self,
        true_deg: f64,
        query: GeoMagneticQuery,
    ) -> Result<f64, DeclinationError> {
        if !true_deg.is_finite() {
            return Err(DeclinationError::NonFiniteInput);
        }
        let est = self.estimate(query)?;
        Ok(true_to_magnetic_deg(true_deg, est.declination_deg))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample_query(lat_deg: f64, lon_deg: f64) -> GeoMagneticQuery {
        GeoMagneticQuery {
            lat_deg,
            lon_deg,
            alt_m: 100.0,
            decimal_year: 2025.0,
        }
    }

    #[test]
    fn rejects_invalid_config_and_coordinates() {
        let bad_cfg = DeclinationConfig {
            min_horizontal_nt: 0.0,
            ..Default::default()
        };
        assert_eq!(
            bad_cfg.validate(),
            Err(DeclinationError::InvalidConfig(
                "min_horizontal_nt must be > 0"
            ))
        );
        let nan_q = GeoMagneticQuery {
            lat_deg: f64::NAN,
            ..sample_query(0.0, 0.0)
        };
        assert_eq!(
            estimate_declination(nan_q),
            Err(DeclinationError::NonFiniteInput)
        );
        assert_eq!(
            estimate_declination(sample_query(91.0, 0.0)),
            Err(DeclinationError::InvalidLatitude)
        );
        assert_eq!(
            estimate_declination(sample_query(0.0, -181.0)),
            Err(DeclinationError::InvalidLongitude)
        );
        let bad_alt = GeoMagneticQuery {
            alt_m: 300_000.0,
            ..sample_query(0.0, 0.0)
        };
        assert_eq!(
            estimate_declination(bad_alt),
            Err(DeclinationError::InvalidAltitude)
        );
        let bad_yr = GeoMagneticQuery {
            decimal_year: 2100.0,
            ..sample_query(0.0, 0.0)
        };
        assert_eq!(
            estimate_declination(bad_yr),
            Err(DeclinationError::InvalidYear)
        );
    }

    #[test]
    fn guards_near_magnetic_pole_when_horizontal_too_weak() {
        let cfg = DeclinationConfig {
            min_horizontal_nt: 50_000.0,
            ..Default::default()
        };
        let res = estimate_declination_with_config(sample_query(82.0, -160.0), &cfg);
        assert_eq!(res, Err(DeclinationError::NearMagneticPole));
    }

    #[test]
    fn hemisphere_inclination_and_regional_declination_match_physics() {
        let north = estimate_declination(sample_query(41.0, 29.0)).unwrap();
        let south = estimate_declination(sample_query(-33.8, 151.2)).unwrap();
        assert!(north.inclination_deg > 45.0);
        assert!(north.declination_deg > 0.0 && north.declination_deg < 20.0);
        assert!(north.field_nt.total_nt > 30_000.0);
        assert!(south.inclination_deg < -45.0);
    }

    #[test]
    fn altitude_attenuates_field_and_secular_drift_matches_rate() {
        let surface = estimate_declination(sample_query(40.0, -105.0)).unwrap();
        let high_alt = estimate_declination(GeoMagneticQuery {
            alt_m: 50_000.0,
            ..sample_query(40.0, -105.0)
        })
        .unwrap();
        assert!(high_alt.field_nt.total_nt < surface.field_nt.total_nt);
        let future = estimate_declination(GeoMagneticQuery {
            decimal_year: 2030.0,
            ..sample_query(40.0, -105.0)
        })
        .unwrap();
        let delta = future.declination_deg - surface.declination_deg;
        assert!((delta - 5.0 * surface.secular_variation_deg_per_yr).abs() < 0.25);
    }

    #[test]
    fn heading_conversions_wrap_and_round_trip() {
        assert!((magnetic_to_true_deg(355.0, 10.0) - 5.0).abs() < 1e-12);
        assert!((true_to_magnetic_deg(5.0, 10.0) - 355.0).abs() < 1e-12);
        let decl_rad = (-12.5_f64).to_radians();
        let mag_rad = 0.25;
        let true_rad = magnetic_to_true_rad(mag_rad, decl_rad);
        assert!(
            (wrap_signed_rad(true_to_magnetic_rad(true_rad, decl_rad) - mag_rad)).abs() < 1e-12
        );
    }

    #[test]
    fn estimator_applies_local_anomaly_and_round_trips() {
        let cfg = DeclinationConfig {
            local_anomaly_deg: 2.5,
            ..Default::default()
        };
        let est = MagneticDeclinationEstimator::new(cfg).unwrap();
        let q = sample_query(37.77, -122.42);
        let base = estimate_declination(q).unwrap();
        let biased = est.estimate(q).unwrap();
        assert!(
            (wrap_signed_rad(biased.declination_rad - base.declination_rad).to_degrees() - 2.5)
                .abs()
                < 1e-9
        );
        let t = est.magnetic_to_true_deg_at(350.0, q).unwrap();
        let m = est.true_to_magnetic_deg_at(t, q).unwrap();
        assert!((m - 350.0).abs() < 1e-9);
        assert_eq!(
            est.magnetic_to_true_deg_at(f64::INFINITY, q),
            Err(DeclinationError::NonFiniteInput)
        );
    }

    #[test]
    fn wrap_helpers_never_return_excluded_upper_bound() {
        assert_eq!(wrap_heading_deg(-1e-15), 0.0);
        assert_eq!(wrap_heading_deg(-2.8e-14), 0.0);
        assert_eq!(wrap_heading_rad(-1e-17), 0.0);
        let below_neg_pi = f64::from_bits((-PI).to_bits() + 1);
        assert_eq!(wrap_signed_rad(below_neg_pi), -PI);
        assert_eq!(true_to_magnetic_deg(5.0, 5.000000000000001), 0.0);
        assert_eq!(magnetic_to_true_deg(0.0, -1e-15), 0.0);
        assert_eq!(magnetic_to_true_rad(0.0, -1e-17), 0.0);
        assert_eq!(true_to_magnetic_rad(0.0, 1e-17), 0.0);
    }

    #[test]
    fn matches_wmm2025_reference_cities_and_validity_window() {
        let cases = [
            (47.6, -122.3, 0.0, 2025.0, 15.08),
            (37.77, -122.42, 0.0, 2025.0, 12.99),
            (40.0, -105.0, 0.0, 2025.0, 7.67),
            (35.68, 139.77, 0.0, 2025.0, -7.87),
            (41.01, 28.98, 0.0, 2025.0, 5.99),
            (43.0, 93.0, 65_000.0, 2025.0, 0.50),
            (-50.0, -103.0, 3_000.0, 2025.0, 27.96),
            (33.0, -118.0, 44_000.0, 2025.5, 11.10),
        ];
        for (lat_deg, lon_deg, alt_m, decimal_year, expected_deg) in cases {
            let est = estimate_declination(GeoMagneticQuery {
                lat_deg,
                lon_deg,
                alt_m,
                decimal_year,
            })
            .unwrap();
            assert!(
                (est.declination_deg - expected_deg).abs() < 0.05,
                "lat={lat_deg} lon={lon_deg}: got {:.3}, expected {expected_deg:.2}",
                est.declination_deg
            );
        }
        assert_eq!(
            estimate_declination(GeoMagneticQuery {
                decimal_year: 2024.9,
                ..sample_query(47.6, -122.3)
            }),
            Err(DeclinationError::InvalidYear)
        );
        assert_eq!(
            estimate_declination(GeoMagneticQuery {
                decimal_year: 2030.1,
                ..sample_query(47.6, -122.3)
            }),
            Err(DeclinationError::InvalidYear)
        );
    }
}
