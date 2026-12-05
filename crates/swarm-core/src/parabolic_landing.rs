//! Ballistic parachute and emergency descent footprint predictor.
use crate::vec3::Vec3;

/// Errors returned by parabolic landing validation and prediction.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LandingError {
    NonFiniteInput,
    InvalidConfig(&'static str),
    NonPositiveAltitude,
    InvalidSafeZone,
}

/// Physical and uncertainty parameters for emergency parachute descent.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ParachuteConfig {
    pub gravity_mps2: f64,
    pub deploy_delay_s: f64,
    pub canopy_sink_rate_mps: f64,
    pub ballistic_tau_s: f64,
    pub wind_sigma_along_mps: f64,
    pub wind_sigma_cross_mps: f64,
    pub deploy_sigma_s: f64,
    pub position_sigma_m: f64,
}

/// Aircraft release state and mean ambient wind in local ENU meters and m/s.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ReleaseState {
    pub position: Vec3,
    pub velocity: Vec3,
    pub wind_xy: [f64; 2],
}

/// 2-sigma horizontal landing dispersion ellipse in local ENU meters.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DispersionEllipse {
    pub center_xy: [f64; 2],
    pub semi_major_m: f64,
    pub semi_minor_m: f64,
    pub orientation_rad: f64,
}

/// Predicted emergency descent duration, impact speed, and 2-sigma footprint.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LandingFootprint {
    pub descent_time_s: f64,
    pub impact_vertical_speed_mps: f64,
    pub ground_hit_during_deploy: bool,
    pub ellipse: DispersionEllipse,
}
