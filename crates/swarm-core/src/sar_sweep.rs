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

fn is_finite_vec3(v: Vec3) -> bool {
    v.x.is_finite() && v.y.is_finite() && v.z.is_finite()
}

impl SarSweepConfig {
    /// Validates datum, geometry, POD target, and kinematic limits.
    pub fn validate(&self) -> Result<(), SarSweepError> {
        let scalars = [
            self.sweep_width_m,
            self.track_spacing_m,
            self.target_pod,
            self.search_radius_m,
            self.cross_track_extent_m,
            self.heading_rad,
            self.cruise_airspeed_mps,
        ];
        if !is_finite_vec3(self.datum_enu_m)
            || !is_finite_vec3(self.wind_enu_mps)
            || !is_finite_vec3(self.drift_velocity_mps)
            || scalars.iter().any(|v| !v.is_finite())
        {
            return Err(SarSweepError::NonFiniteInput);
        }
        if self.sweep_width_m <= 0.0 || self.track_spacing_m <= 0.0 {
            return Err(SarSweepError::InvalidConfig("sweep width and spacing must be > 0"));
        }
        if self.search_radius_m <= 0.0 || self.cross_track_extent_m <= 0.0 {
            return Err(SarSweepError::InvalidConfig("search extents must be > 0"));
        }
        if self.cruise_airspeed_mps <= 0.0 || !(0.0..1.0).contains(&self.target_pod) || self.target_pod == 0.0 {
            return Err(SarSweepError::InvalidConfig("invalid airspeed or target POD"));
        }
        if self.max_waypoints < 2 {
            return Err(SarSweepError::InvalidConfig("max_waypoints must be >= 2"));
        }
        if self.wind_enu_mps.x.hypot(self.wind_enu_mps.y) >= self.cruise_airspeed_mps {
            return Err(SarSweepError::ExcessiveWind);
        }
        Ok(())
    }
}
