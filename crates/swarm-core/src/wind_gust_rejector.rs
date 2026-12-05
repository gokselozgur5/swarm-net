//! Feedforward wind gust rejection and attitude tilt compensation observer.

use crate::vec3::Vec3;

/// Errors returned by wind gust observer and tilt compensation operations.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WindGustError {
    NonFiniteInput,
    InvalidConfig(&'static str),
    InvalidDt,
}

/// Physical parameters, observer cutoffs, and limits for wind gust rejection.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WindRejectorConfig {
    pub mass_kg: f64,
    pub drag_coeff_n_per_mps: f64,
    pub gravity_mps2: f64,
    pub observer_cutoff_hz: f64,
    pub baseline_cutoff_hz: f64,
    pub airspeed_blend_gain: f64,
    pub feedforward_gain: f64,
    pub gust_threshold_mps: f64,
    pub gust_accel_threshold_mps2: f64,
    pub max_ff_accel_mps2: f64,
    pub max_tilt_rad: f64,
    pub max_tilt_rate_rad_s: f64,
}

impl Default for WindRejectorConfig {
    fn default() -> Self {
        Self {
            mass_kg: 2.0,
            drag_coeff_n_per_mps: 0.45,
            gravity_mps2: 9.80665,
            observer_cutoff_hz: 2.5,
            baseline_cutoff_hz: 0.15,
            airspeed_blend_gain: 0.65,
            feedforward_gain: 0.85,
            gust_threshold_mps: 2.5,
            gust_accel_threshold_mps2: 1.5,
            max_ff_accel_mps2: 6.0,
            max_tilt_rad: 0.45,
            max_tilt_rate_rad_s: 2.5,
        }
    }
}
