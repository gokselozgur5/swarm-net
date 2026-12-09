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
            min_year: 1950.0,
            max_year: 2050.0,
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
const EARTH_MAG_RADIUS_M: f64 = 6_371_200.0;

#[derive(Debug, Clone, Copy)]
struct GaussCoeff {
    n: u8,
    m: u8,
    g: f64,
    h: f64,
    dg: f64,
    dh: f64,
}

// Low-order WMM2025 Schmidt quasi-normalized Gauss coefficients (nT, nT/yr).
const GAUSS_TERMS: [GaussCoeff; 5] = [
    GaussCoeff {
        n: 1,
        m: 0,
        g: -29_351.8,
        h: 0.0,
        dg: 12.0,
        dh: 0.0,
    },
    GaussCoeff {
        n: 1,
        m: 1,
        g: -1_410.8,
        h: 4_545.4,
        dg: 9.7,
        dh: -21.5,
    },
    GaussCoeff {
        n: 2,
        m: 0,
        g: -2_556.6,
        h: 0.0,
        dg: -11.6,
        dh: 0.0,
    },
    GaussCoeff {
        n: 2,
        m: 1,
        g: 2_951.1,
        h: -3_133.6,
        dg: -5.2,
        dh: -27.7,
    },
    GaussCoeff {
        n: 2,
        m: 2,
        g: 1_649.3,
        h: -815.1,
        dg: -8.0,
        dh: -25.3,
    },
];

fn schmidt_basis(n: u8, m: u8, mu: f64, nu: f64) -> (f64, f64, f64) {
    let s3 = 3.0_f64.sqrt();
    match (n, m) {
        (1, 0) => (mu, -nu, 0.0),
        (1, 1) => (nu, mu, 1.0),
        (2, 0) => (0.5 * (3.0 * mu * mu - 1.0), -3.0 * mu * nu, 0.0),
        (2, 1) => (s3 * mu * nu, s3 * (mu * mu - nu * nu), s3 * mu),
        (2, 2) => (0.5 * s3 * nu * nu, s3 * mu * nu, 0.5 * s3 * nu),
        _ => (0.0, 0.0, 0.0),
    }
}

/// Computes local NED geomagnetic flux density components in nanotesla.
pub fn compute_ned_field(query: GeoMagneticQuery) -> MagneticFieldVector {
    let (mu, nu) = query.lat_deg.to_radians().sin_cos();
    let lon_rad = query.lon_deg.to_radians();
    let ratio = EARTH_MAG_RADIUS_M / (EARTH_MAG_RADIUS_M + query.alt_m);
    let dt = query.decimal_year - WMM_EPOCH_YEAR;
    let (mut x, mut y, mut z) = (0.0, 0.0, 0.0);
    for c in GAUSS_TERMS {
        let scale = ratio.powi(c.n as i32 + 2);
        let g = c.g + c.dg * dt;
        let h = c.h + c.dh * dt;
        let (sin_m, cos_m) = ((c.m as f64) * lon_rad).sin_cos();
        let gh = g * cos_m + h * sin_m;
        let (p, dp, p_sin) = schmidt_basis(c.n, c.m, mu, nu);
        x += scale * gh * dp;
        y += scale * (c.m as f64) * (g * sin_m - h * cos_m) * p_sin;
        z -= scale * (c.n as f64 + 1.0) * gh * p;
    }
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
            (40.015, -105.27, 0.0, 2025.0, 7.67),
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
