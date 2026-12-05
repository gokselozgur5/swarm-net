//! Adaptive Search and Rescue (SAR) sweep planner with wind drift compensation and POD coverage.

use std::fmt;

use crate::vec3::Vec3;

/// Errors returned by SAR sweep configuration validation and planning.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SarSweepError {
    NonFiniteInput,
    InvalidConfig(&'static str),
    ExcessiveWind,
}

impl fmt::Display for SarSweepError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NonFiniteInput => write!(f, "SAR sweep inputs must be finite"),
            Self::InvalidConfig(msg) => write!(f, "invalid SAR sweep config: {msg}"),
            Self::ExcessiveWind => write!(f, "wind exceeds cruise airspeed margin"),
        }
    }
}

impl std::error::Error for SarSweepError {}

/// Supported SAR search pattern geometries.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SweepPattern {
    ExpandingSquare,
    ParallelTrack,
}

/// Configuration for adaptive SAR sweep planning and drift compensation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SarSweepConfig {
    pub datum_enu_m: Vec3,
    pub pattern: SweepPattern,
    pub sweep_width_m: f64,
    pub track_spacing_m: f64,
    pub target_pod: f64,
    pub search_radius_m: f64,
    pub cross_track_extent_m: f64,
    pub heading_rad: f64,
    pub cruise_airspeed_mps: f64,
    pub wind_enu_mps: Vec3,
    pub drift_velocity_mps: Vec3,
    pub adaptive_refinement: bool,
    pub max_waypoints: usize,
}
