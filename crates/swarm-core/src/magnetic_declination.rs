//! Geomagnetic declination, inclination, and heading conversion primitives.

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
            return Err(DeclinationError::InvalidConfig("min_horizontal_nt must be > 0"));
        }
        if !self.local_anomaly_deg.is_finite() || !(-45.0..=45.0).contains(&self.local_anomaly_deg) {
            return Err(DeclinationError::InvalidConfig("local_anomaly_deg out of range"));
        }
        if !self.min_year.is_finite() || !self.max_year.is_finite() || self.min_year >= self.max_year {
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
