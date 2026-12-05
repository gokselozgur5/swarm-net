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

impl Default for SarSweepConfig {
    fn default() -> Self {
        Self {
            datum_enu_m: Vec3::new(0.0, 0.0, 50.0),
            pattern: SweepPattern::ExpandingSquare,
            sweep_width_m: 40.0,
            track_spacing_m: 40.0,
            target_pod: 0.75,
            search_radius_m: 200.0,
            cross_track_extent_m: 200.0,
            heading_rad: 0.0,
            cruise_airspeed_mps: 15.0,
            wind_enu_mps: Vec3::default(),
            drift_velocity_mps: Vec3::default(),
            adaptive_refinement: true,
            max_waypoints: 256,
        }
    }
}

/// Ground-stabilized SAR waypoint with wind crab kinematics and leg POD.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SweepWaypoint {
    pub position_enu_m: Vec3,
    pub eta_s: f64,
    pub track_heading_rad: f64,
    pub air_heading_rad: f64,
    pub crab_angle_rad: f64,
    pub groundspeed_mps: f64,
    pub leg_pod: f64,
}

/// Complete SAR sweep plan with POD coverage and drift summary.
#[derive(Debug, Clone, PartialEq)]
pub struct SweepPlan {
    pub pattern: SweepPattern,
    pub waypoints: Vec<SweepWaypoint>,
    pub effective_spacing_m: f64,
    pub single_pass_pod: f64,
    pub cumulative_pod: f64,
    pub total_distance_m: f64,
    pub total_duration_s: f64,
    pub total_drift_offset_m: Vec3,
}
