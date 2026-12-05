//! Slung payload anti-sway damping, cable tension, and swing envelope primitives.

/// Errors returned by slung payload configuration and control checks.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum PayloadSlingError {
    InvalidConfig(&'static str),
    NonFiniteInput,
    NegativeValue,
    NonPositiveTimestep,
}

/// Safety classification for slung payload swing and cable tension.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SlingEnvelopeStatus {
    Safe,
    SwingWarning,
    SwingExceeded,
    TensionLow,
    TensionExceeded,
}

/// Physical and controller configuration for a slung payload system.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PayloadSlingConfig {
    pub cable_length_m: f64,
    pub payload_mass_kg: f64,
    pub damping_angle_gain: f64,
    pub damping_rate_gain: f64,
    pub max_accel_cmd_mps2: f64,
    pub max_swing_angle_rad: f64,
    pub warning_swing_ratio: f64,
    pub min_tension_n: f64,
    pub max_tension_n: f64,
    pub gravity_mps2: f64,
}
