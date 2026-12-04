//! 3D wind shear and gust alert estimation for UAV flight safety.

use crate::vec3::Vec3;

/// Wind measurement sample at a 3D position and timestamp.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WindSample {
    pub position_m: Vec3,
    pub wind_mps: Vec3,
    pub timestamp_s: f64,
}

/// Threshold configuration for wind shear and gust alerting.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ShearConfig {
    pub advisory_shear_s: f64,
    pub warning_shear_s: f64,
    pub critical_shear_s: f64,
    pub advisory_gust_mps: f64,
    pub warning_gust_mps: f64,
    pub critical_gust_mps: f64,
    pub min_altitude_delta_m: f64,
    pub min_horizontal_delta_m: f64,
}

impl Default for ShearConfig {
    fn default() -> Self {
        Self {
            advisory_shear_s: 0.08,
            warning_shear_s: 0.15,
            critical_shear_s: 0.25,
            advisory_gust_mps: 4.0,
            warning_gust_mps: 8.0,
            critical_gust_mps: 12.0,
            min_altitude_delta_m: 1.0,
            min_horizontal_delta_m: 1.0,
        }
    }
}

/// Gust statistics derived from a sliding window of wind samples.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GustEstimate {
    pub mean_speed_mps: f64,
    pub peak_speed_mps: f64,
    pub gust_spread_mps: f64,
    pub gust_factor: f64,
}

/// Flight safety alert level for wind shear and gust conditions.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum WindShearAlert {
    Nominal,
    Advisory,
    Warning,
    Critical,
}
