//! Wake vortex and rotor wash separation guard for multi-UAV operations.

use crate::vec3::Vec3;

/// Errors returned by wake turbulence validation and geometry queries.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WakeError {
    InvalidConfig(&'static str),
    NonFiniteInput,
    InvalidGeometry(&'static str),
}

/// Qualitative wake encounter risk level for a trailing aircraft.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum WakeSeverity {
    Clear,
    Caution,
    Hazardous,
    Severe,
}

/// Physical and safety threshold parameters for wake turbulence guarding.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WakeConfig {
    pub cone_half_angle_rad: f64,
    pub max_wake_length_m: f64,
    pub downwash_sink_ratio: f64,
    pub core_radius_ratio: f64,
    pub decay_distance_m: f64,
    pub caution_velocity_mps: f64,
    pub hazard_velocity_mps: f64,
    pub severe_velocity_mps: f64,
    pub lateral_margin_m: f64,
    pub vertical_margin_m: f64,
}

impl Default for WakeConfig {
    fn default() -> Self {
        Self {
            cone_half_angle_rad: 0.18,
            max_wake_length_m: 120.0,
            downwash_sink_ratio: 0.06,
            core_radius_ratio: 0.05,
            decay_distance_m: 45.0,
            caution_velocity_mps: 1.5,
            hazard_velocity_mps: 3.5,
            severe_velocity_mps: 6.5,
            lateral_margin_m: 2.0,
            vertical_margin_m: 2.5,
        }
    }
}

impl WakeConfig {
    /// Validates geometry angles, decay scales, and velocity thresholds.
    pub fn validate(&self) -> Result<(), WakeError> {
        let vals = [
            self.cone_half_angle_rad, self.max_wake_length_m, self.downwash_sink_ratio,
            self.core_radius_ratio, self.decay_distance_m, self.caution_velocity_mps,
            self.hazard_velocity_mps, self.severe_velocity_mps,
            self.lateral_margin_m, self.vertical_margin_m,
        ];
        if vals.iter().any(|v| !v.is_finite()) {
            return Err(WakeError::InvalidConfig("config fields must be finite"));
        }
        if self.cone_half_angle_rad <= 0.0 || self.cone_half_angle_rad >= std::f64::consts::FRAC_PI_2
            || self.max_wake_length_m <= 0.0 || self.decay_distance_m <= 0.0
            || self.core_radius_ratio <= 0.0 || self.downwash_sink_ratio < 0.0
            || self.lateral_margin_m < 0.0 || self.vertical_margin_m < 0.0
        {
            return Err(WakeError::InvalidConfig("invalid wake geometry parameter"));
        }
        if self.caution_velocity_mps <= 0.0
            || self.hazard_velocity_mps <= self.caution_velocity_mps
            || self.severe_velocity_mps <= self.hazard_velocity_mps
        {
            return Err(WakeError::InvalidConfig("velocity thresholds must ascend"));
        }
        Ok(())
    }
}

/// State and aerodynamic wake source parameters of a leading aircraft.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WakeLeader {
    pub position_m: Vec3,
    pub velocity_mps: Vec3,
    pub rotor_span_m: f64,
    pub circulation_m2s: f64,
}

/// Relative position of a trailing drone inside or near a leader wake cone.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WakeGeometry {
    pub axial_dist_m: f64,
    pub radial_dist_m: f64,
    pub lateral_offset_m: f64,
    pub vertical_offset_m: f64,
    pub cone_radius_m: f64,
    pub in_wake_cone: bool,
}

/// Actionable wake encounter assessment and separation advisory.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SeparationAdvisory {
    pub severity: WakeSeverity,
    pub in_wake_cone: bool,
    pub axial_dist_m: f64,
    pub radial_dist_m: f64,
    pub cone_radius_m: f64,
    pub induced_velocity_mps: f64,
    pub safe_lateral_sep_m: f64,
    pub safe_vertical_sep_m: f64,
    pub recommended_lateral_shift_m: f64,
    pub recommended_climb_m: f64,
}
