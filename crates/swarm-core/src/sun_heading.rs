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
    AmbiguousHeading,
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
    /// Gregorian civil year in the inclusive range 1 through 9999.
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
        2 => {
            if leap {
                29
            } else {
                28
            }
        }
        _ => 0,
    }
}

impl UtcTimestamp {
    /// Validates civil UTC date and time field ranges.
    pub fn validate(&self) -> Result<(), SunHeadingError> {
        if !self.second.is_finite() {
            return Err(SunHeadingError::NonFiniteInput);
        }
        if !(1..=9999).contains(&self.year) {
            return Err(SunHeadingError::InvalidTimestamp("year must be 1..=9999"));
        }
        if !(1..=12).contains(&self.month) {
            return Err(SunHeadingError::InvalidTimestamp("month must be 1..=12"));
        }
        let max_day = days_in_month(self.year, self.month);
        if self.day < 1 || self.day > max_day {
            return Err(SunHeadingError::InvalidTimestamp(
                "day out of range for month",
            ));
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

/// Tuning thresholds and uncertainty parameters for sun-compass heading estimation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SunHeadingConfig {
    pub min_elevation_rad: f64,
    pub max_elevation_rad: f64,
    pub max_elevation_residual_rad: f64,
    pub nominal_obs_sigma_rad: f64,
}

impl Default for SunHeadingConfig {
    fn default() -> Self {
        Self {
            min_elevation_rad: 2.0_f64.to_radians(),
            max_elevation_rad: 85.0_f64.to_radians(),
            max_elevation_residual_rad: 10.0_f64.to_radians(),
            nominal_obs_sigma_rad: 1.0_f64.to_radians(),
        }
    }
}

impl SunHeadingConfig {
    /// Validates elevation gates and nominal sensor noise parameters.
    pub fn validate(&self) -> Result<(), SunHeadingError> {
        let vals = [
            self.min_elevation_rad,
            self.max_elevation_rad,
            self.max_elevation_residual_rad,
            self.nominal_obs_sigma_rad,
        ];
        if vals.iter().any(|v| !v.is_finite()) {
            return Err(SunHeadingError::NonFiniteInput);
        }
        if self.min_elevation_rad <= -FRAC_PI_2 || self.max_elevation_rad >= FRAC_PI_2 {
            return Err(SunHeadingError::InvalidConfig(
                "elevation bounds must be within (-pi/2, pi/2)",
            ));
        }
        if self.min_elevation_rad >= self.max_elevation_rad {
            return Err(SunHeadingError::InvalidConfig(
                "min_elevation_rad must be < max_elevation_rad",
            ));
        }
        if self.max_elevation_residual_rad <= 0.0 || self.nominal_obs_sigma_rad <= 0.0 {
            return Err(SunHeadingError::InvalidConfig(
                "residual and sigma thresholds must be positive",
            ));
        }
        Ok(())
    }
}

/// Wraps an angle in radians into `[0, 2*PI)`.
pub fn wrap_2pi(rad: f64) -> f64 {
    let wrapped = rad.rem_euclid(TAU);
    if wrapped >= TAU {
        0.0
    } else {
        wrapped
    }
}

/// Wraps an angle in radians into `(-PI, PI]`.
pub fn wrap_pi(rad: f64) -> f64 {
    let w = (rad + PI).rem_euclid(TAU) - PI;
    if w <= -PI {
        w + TAU
    } else {
        w
    }
}

fn solar_equatorial_coords(jd: f64) -> (f64, f64) {
    let t = (jd - 2451545.0) / 36525.0;
    let l0 = (280.46646 + t * (36000.76983 + 0.0003032 * t)).rem_euclid(360.0);
    let m_rad = (357.52911 + t * (35999.05029 - 0.0001537 * t))
        .rem_euclid(360.0)
        .to_radians();
    let c = (1.914602 - t * (0.004817 + 0.000014 * t)) * m_rad.sin()
        + (0.019993 - 0.000101 * t) * (2.0 * m_rad).sin()
        + 0.000289 * (3.0 * m_rad).sin();
    let omega = (125.04 - 1934.136 * t).to_radians();
    let lambda = (l0 + c - 0.00569 - 0.00478 * omega.sin()).to_radians();
    let eps0 = 23.0 + (26.0 + (21.448 - t * (46.815 + t * (0.00059 - t * 0.001813))) / 60.0) / 60.0;
    let eps = (eps0 + 0.00256 * omega.cos()).to_radians();
    let decl = (eps.sin() * lambda.sin()).asin();
    let ra = (eps.cos() * lambda.sin()).atan2(lambda.cos());
    (ra, decl)
}

/// Computes topocentric solar azimuth (clockwise from True North) and elevation from lat/lon and UTC time.
pub fn compute_sun_position(
    loc: GeoLocation,
    utc: UtcTimestamp,
) -> Result<SunPosition, SunHeadingError> {
    loc.validate()?;
    let jd = utc.julian_day()?;
    let n = jd - 2451545.0;
    let t = n / 36525.0;
    let (ra, decl) = solar_equatorial_coords(jd);
    let gmst_deg = (280.46061837 + 360.98564736629 * n + 0.000387933 * t * t
        - t * t * t / 38710000.0)
        .rem_euclid(360.0);
    let lst_rad = wrap_2pi((gmst_deg + loc.lon_deg).to_radians());
    let hour_angle = wrap_pi(lst_rad - ra);
    let lat = loc.lat_deg.to_radians();
    let (sin_lat, cos_lat) = lat.sin_cos();
    let (sin_dec, cos_dec) = decl.sin_cos();
    let (sin_ha, cos_ha) = hour_angle.sin_cos();
    let elevation = (sin_lat * sin_dec + cos_lat * cos_dec * cos_ha)
        .clamp(-1.0, 1.0)
        .asin();
    let north = cos_lat * sin_dec - sin_lat * cos_dec * cos_ha;
    let east = -cos_dec * sin_ha;
    let azimuth = wrap_2pi(east.atan2(north));
    Ok(SunPosition {
        azimuth_rad: azimuth,
        elevation_rad: elevation,
        declination_rad: decl,
        hour_angle_rad: hour_angle,
    })
}

/// Rotates a body-frame FRD sun vector into the horizontal plane using roll and pitch.
pub fn tilt_level_sun_vector(
    body_vec: Vec3,
    roll_rad: f64,
    pitch_rad: f64,
) -> Result<Vec3, SunHeadingError> {
    if !body_vec.x.is_finite()
        || !body_vec.y.is_finite()
        || !body_vec.z.is_finite()
        || !roll_rad.is_finite()
        || !pitch_rad.is_finite()
    {
        return Err(SunHeadingError::NonFiniteInput);
    }
    let norm = body_vec.norm();
    if norm < 1e-9 {
        return Err(SunHeadingError::DegenerateVector);
    }
    let (sr, cr) = roll_rad.sin_cos();
    let (sp, cp) = pitch_rad.sin_cos();
    let x1 = body_vec.x / norm;
    let y1 = (body_vec.y * cr - body_vec.z * sr) / norm;
    let z1 = (body_vec.y * sr + body_vec.z * cr) / norm;
    Ok(Vec3::new(x1 * cp + z1 * sp, y1, -x1 * sp + z1 * cp))
}

impl SunObservation {
    /// Builds a horizontal body-frame sun observation from a leveled FRD sun direction vector.
    pub fn from_body_vector(leveled_frd: Vec3) -> Result<Self, SunHeadingError> {
        if !leveled_frd.x.is_finite() || !leveled_frd.y.is_finite() || !leveled_frd.z.is_finite() {
            return Err(SunHeadingError::NonFiniteInput);
        }
        let horiz = leveled_frd.x.hypot(leveled_frd.y);
        if horiz.hypot(leveled_frd.z) < 1e-9 {
            return Err(SunHeadingError::DegenerateVector);
        }
        Ok(Self {
            body_azimuth_rad: wrap_2pi(leveled_frd.y.atan2(leveled_frd.x)),
            body_elevation_rad: (-leveled_frd.z).atan2(horiz),
        })
    }
}

impl SunObservation {
    /// Validates observation finiteness and elevation bounds `[-pi/2, pi/2]`.
    pub fn validate(&self) -> Result<(), SunHeadingError> {
        if !self.body_azimuth_rad.is_finite() || !self.body_elevation_rad.is_finite() {
            return Err(SunHeadingError::NonFiniteInput);
        }
        if !(-FRAC_PI_2..=FRAC_PI_2).contains(&self.body_elevation_rad) {
            return Err(SunHeadingError::InvalidElevation);
        }
        Ok(())
    }
}

/// Estimates True North heading (clockwise `[0, 2*PI)`) from a sun observation.
pub fn estimate_sun_heading(
    loc: GeoLocation,
    utc: UtcTimestamp,
    obs: SunObservation,
    cfg: &SunHeadingConfig,
) -> Result<HeadingEstimate, SunHeadingError> {
    cfg.validate()?;
    obs.validate()?;
    let sun = compute_sun_position(loc, utc)?;
    if sun.elevation_rad < cfg.min_elevation_rad {
        return Err(SunHeadingError::SunTooLow);
    }
    if sun.elevation_rad > cfg.max_elevation_rad {
        return Err(SunHeadingError::SunNearZenith);
    }
    let elev_res = (obs.body_elevation_rad - sun.elevation_rad).abs();
    if elev_res > cfg.max_elevation_residual_rad {
        return Err(SunHeadingError::ElevationMismatch);
    }
    let heading_rad = wrap_2pi(sun.azimuth_rad - obs.body_azimuth_rad);
    let sigma = cfg.nominal_obs_sigma_rad / sun.elevation_rad.cos().max(1e-3);
    let elev_score = (1.0 - elev_res / cfg.max_elevation_residual_rad).clamp(0.0, 1.0);
    let zenith_score = sun.elevation_rad.cos().clamp(0.0, 1.0);
    let confidence = (elev_score * zenith_score).clamp(0.0, 1.0);
    Ok(HeadingEstimate {
        heading_rad,
        heading_deg: heading_rad.to_degrees(),
        solar_azimuth_rad: sun.azimuth_rad,
        solar_elevation_rad: sun.elevation_rad,
        elevation_residual_rad: elev_res,
        estimated_sigma_rad: sigma,
        confidence,
    })
}

/// Estimates True North heading directly from a raw FRD body sun vector and attitude.
pub fn estimate_heading_from_body_vec(
    loc: GeoLocation,
    utc: UtcTimestamp,
    body_vec: Vec3,
    roll_rad: f64,
    pitch_rad: f64,
    cfg: &SunHeadingConfig,
) -> Result<HeadingEstimate, SunHeadingError> {
    let leveled = tilt_level_sun_vector(body_vec, roll_rad, pitch_rad)?;
    let obs = SunObservation::from_body_vector(leveled)?;
    estimate_sun_heading(loc, utc, obs, cfg)
}

/// Accumulates sun-compass heading estimates and fuses them on the circle.
#[derive(Debug, Clone)]
pub struct SunCompassEstimator {
    config: SunHeadingConfig,
    sum_sin: f64,
    sum_cos: f64,
    sum_weight: f64,
    count: usize,
}

impl SunCompassEstimator {
    /// Creates an empty estimator validated against `config`.
    pub fn new(config: SunHeadingConfig) -> Result<Self, SunHeadingError> {
        config.validate()?;
        Ok(Self {
            config,
            sum_sin: 0.0,
            sum_cos: 0.0,
            sum_weight: 0.0,
            count: 0,
        })
    }

    /// Incorporates one sun observation using inverse-variance weighting.
    pub fn push_observation(
        &mut self,
        loc: GeoLocation,
        utc: UtcTimestamp,
        obs: SunObservation,
    ) -> Result<HeadingEstimate, SunHeadingError> {
        let est = estimate_sun_heading(loc, utc, obs, &self.config)?;
        let w = 1.0 / (est.estimated_sigma_rad * est.estimated_sigma_rad).max(1e-12);
        self.sum_sin += w * est.heading_rad.sin();
        self.sum_cos += w * est.heading_rad.cos();
        self.sum_weight += w;
        self.count += 1;
        Ok(est)
    }

    /// Returns the circular resultant length `R` in `[0, 1]` as an agreement measure.
    pub fn resultant_length(&self) -> f64 {
        if self.count == 0 || self.sum_weight <= 0.0 {
            return 0.0;
        }
        let r = self.sum_sin.hypot(self.sum_cos) / self.sum_weight;
        if r.is_finite() {
            r.clamp(0.0, 1.0)
        } else {
            0.0
        }
    }

    /// Clears all accumulated observations.
    pub fn reset(&mut self) {
        self.sum_sin = 0.0;
        self.sum_cos = 0.0;
        self.sum_weight = 0.0;
        self.count = 0;
    }

    /// Returns the fused True North heading in radians `[0, 2*PI)` and sample count.
    pub fn fused_heading(&self) -> Result<(f64, usize), SunHeadingError> {
        if self.count == 0 || self.sum_weight <= 0.0 {
            return Err(SunHeadingError::NoObservations);
        }
        let r = self.sum_sin.hypot(self.sum_cos) / self.sum_weight;
        if !r.is_finite() || r <= 1e-12 {
            return Err(SunHeadingError::AmbiguousHeading);
        }
        Ok((wrap_2pi(self.sum_sin.atan2(self.sum_cos)), self.count))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn wrap_2pi_stays_below_tau() {
        assert_eq!(wrap_2pi(-1e-16), 0.0);
        assert!(wrap_2pi(-1e-16) < TAU);
        assert_eq!(wrap_2pi(TAU), 0.0);
        assert_eq!(wrap_2pi(-TAU), 0.0);
    }

    #[test]
    fn julian_day_checks_civil_year_bounds() {
        let mut date = UtcTimestamp {
            year: 1,
            month: 1,
            day: 1,
            hour: 0,
            minute: 0,
            second: 0.0,
        };
        for (year, month) in [(i32::MIN, 1), (i32::MAX, 6), (0, 2), (10_000, 3)] {
            date.year = year;
            date.month = month;
            assert!(matches!(
                date.julian_day(),
                Err(SunHeadingError::InvalidTimestamp(_))
            ));
        }
        for year in [1, 9999] {
            date.year = year;
            assert!(date.julian_day().is_ok());
        }
    }

    #[test]
    fn julian_day_j2000_and_leap_year() {
        let j2000 = UtcTimestamp {
            year: 2000,
            month: 1,
            day: 1,
            hour: 12,
            minute: 0,
            second: 0.0,
        };
        assert!((j2000.julian_day().unwrap() - 2451545.0).abs() < 1e-9);
        let leap = UtcTimestamp {
            year: 2024,
            month: 2,
            day: 29,
            hour: 0,
            minute: 0,
            second: 0.0,
        };
        assert!(leap.validate().is_ok());
        let non_leap = UtcTimestamp {
            year: 2023,
            month: 2,
            day: 29,
            hour: 0,
            minute: 0,
            second: 0.0,
        };
        assert!(matches!(
            non_leap.validate(),
            Err(SunHeadingError::InvalidTimestamp(_))
        ));
    }

    #[test]
    fn validation_rejects_bad_coords_and_config() {
        assert_eq!(
            GeoLocation {
                lat_deg: 91.0,
                lon_deg: 0.0
            }
            .validate(),
            Err(SunHeadingError::InvalidLatitude)
        );
        assert_eq!(
            GeoLocation {
                lat_deg: 0.0,
                lon_deg: -181.0
            }
            .validate(),
            Err(SunHeadingError::InvalidLongitude)
        );
        assert_eq!(
            GeoLocation {
                lat_deg: f64::NAN,
                lon_deg: 0.0
            }
            .validate(),
            Err(SunHeadingError::NonFiniteInput)
        );
        let bad_cfg = SunHeadingConfig {
            min_elevation_rad: 1.0,
            max_elevation_rad: 0.5,
            ..Default::default()
        };
        assert!(matches!(
            bad_cfg.validate(),
            Err(SunHeadingError::InvalidConfig(_))
        ));
    }

    #[test]
    fn solar_noon_summer_solstice_greenwich() {
        let loc = GeoLocation {
            lat_deg: 51.4779,
            lon_deg: 0.0,
        };
        let utc = UtcTimestamp {
            year: 2025,
            month: 6,
            day: 21,
            hour: 12,
            minute: 2,
            second: 0.0,
        };
        let pos = compute_sun_position(loc, utc).unwrap();
        let az_deg = pos.azimuth_rad.to_degrees();
        let el_deg = pos.elevation_rad.to_degrees();
        assert!((az_deg - 180.0).abs() < 1.5, "az_deg={az_deg}");
        assert!((el_deg - 61.96).abs() < 0.3, "el_deg={el_deg}");
    }

    #[test]
    fn heading_estimation_and_error_gates() {
        let loc = GeoLocation {
            lat_deg: 51.4779,
            lon_deg: 0.0,
        };
        let day = UtcTimestamp {
            year: 2025,
            month: 6,
            day: 21,
            hour: 12,
            minute: 2,
            second: 0.0,
        };
        let sun = compute_sun_position(loc, day).unwrap();
        let cfg = SunHeadingConfig::default();
        let obs = SunObservation {
            body_azimuth_rad: wrap_2pi(sun.azimuth_rad - 350.0_f64.to_radians()),
            body_elevation_rad: sun.elevation_rad,
        };
        let est = estimate_sun_heading(loc, day, obs, &cfg).unwrap();
        assert!(wrap_pi(est.heading_rad - 350.0_f64.to_radians()).abs() < 1e-9);
        assert!(est.confidence > 0.4);
        let bad_el = SunObservation {
            body_elevation_rad: sun.elevation_rad - 0.3,
            ..obs
        };
        assert_eq!(
            estimate_sun_heading(loc, day, bad_el, &cfg),
            Err(SunHeadingError::ElevationMismatch)
        );
        let night = UtcTimestamp { hour: 0, ..day };
        assert_eq!(
            estimate_sun_heading(loc, night, obs, &cfg),
            Err(SunHeadingError::SunTooLow)
        );
        let eq = UtcTimestamp {
            year: 2025,
            month: 3,
            day: 20,
            hour: 12,
            minute: 7,
            second: 30.0,
        };
        assert_eq!(
            estimate_sun_heading(
                GeoLocation {
                    lat_deg: 0.0,
                    lon_deg: 0.0
                },
                eq,
                obs,
                &cfg
            ),
            Err(SunHeadingError::SunNearZenith)
        );
    }

    #[test]
    fn tilt_leveling_and_circular_fusion() {
        let loc = GeoLocation {
            lat_deg: 39.93,
            lon_deg: 32.86,
        };
        let utc = UtcTimestamp {
            year: 2025,
            month: 5,
            day: 15,
            hour: 10,
            minute: 0,
            second: 0.0,
        };
        let sun = compute_sun_position(loc, utc).unwrap();
        let true_hdg = 42.0_f64.to_radians();
        let body_az = sun.azimuth_rad - true_hdg;
        let v_lvl = Vec3::new(
            sun.elevation_rad.cos() * body_az.cos(),
            sun.elevation_rad.cos() * body_az.sin(),
            -sun.elevation_rad.sin(),
        );
        let (roll, pitch) = (12.0_f64.to_radians(), -8.0_f64.to_radians());
        let (sr, cr, sp, cp) = (roll.sin(), roll.cos(), pitch.sin(), pitch.cos());
        let v_p = Vec3::new(
            v_lvl.x * cp - v_lvl.z * sp,
            v_lvl.y,
            v_lvl.x * sp + v_lvl.z * cp,
        );
        let v_body = Vec3::new(v_p.x, v_p.y * cr + v_p.z * sr, -v_p.y * sr + v_p.z * cr);
        let cfg = SunHeadingConfig::default();
        let est = estimate_heading_from_body_vec(loc, utc, v_body, roll, pitch, &cfg).unwrap();
        assert!(wrap_pi(est.heading_rad - true_hdg).abs() < 1e-9);
        let mut comp = SunCompassEstimator::new(cfg).unwrap();
        assert_eq!(comp.fused_heading(), Err(SunHeadingError::NoObservations));
        for hdg_deg in [359.0_f64, 1.0_f64] {
            let obs = SunObservation {
                body_azimuth_rad: wrap_2pi(sun.azimuth_rad - hdg_deg.to_radians()),
                body_elevation_rad: sun.elevation_rad,
            };
            comp.push_observation(loc, utc, obs).unwrap();
        }
        let (fused, count) = comp.fused_heading().unwrap();
        assert_eq!(count, 2);
        assert!(wrap_pi(fused).abs() < 1e-9);
    }

    #[test]
    fn fused_heading_rejects_cancelling_observations() {
        let loc = GeoLocation {
            lat_deg: 39.93,
            lon_deg: 32.86,
        };
        let utc = UtcTimestamp {
            year: 2025,
            month: 5,
            day: 15,
            hour: 10,
            minute: 0,
            second: 0.0,
        };
        let sun = compute_sun_position(loc, utc).unwrap();
        let cfg = SunHeadingConfig::default();

        for headings in [&[90.0_f64, 270.0][..], &[0.0, 180.0], &[10.0, 130.0, 250.0]] {
            let mut comp = SunCompassEstimator::new(cfg).unwrap();
            for &hdg_deg in headings {
                let obs = SunObservation {
                    body_azimuth_rad: wrap_2pi(sun.azimuth_rad - hdg_deg.to_radians()),
                    body_elevation_rad: sun.elevation_rad,
                };
                comp.push_observation(loc, utc, obs).unwrap();
            }
            assert_eq!(
                comp.fused_heading(),
                Err(SunHeadingError::AmbiguousHeading),
                "expected AmbiguousHeading for cancelling headings {headings:?}"
            );
            assert!(comp.resultant_length() <= 1e-12);
            comp.reset();
            assert_eq!(comp.fused_heading(), Err(SunHeadingError::NoObservations));
            assert_eq!(comp.resultant_length(), 0.0);
        }
    }
}
