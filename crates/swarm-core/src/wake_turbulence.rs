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
