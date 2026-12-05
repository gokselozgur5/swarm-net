//! Tethered drone and UGV winch tension, catenary sag, and safety envelope primitives.

/// Errors returned by tether winch configuration and operation checks.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum TetherWinchError {
    InvalidConfig(&'static str),
    NonFiniteInput,
    NegativeValue,
    MaxLengthExceeded { requested_m: f64, max_m: f64 },
    TensionLimitExceeded { tension_n: f64, max_n: f64 },
}

/// Classification of tether operating envelope checks.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EnvelopeStatus {
    Safe,
    BelowMinAltitude,
    AboveMaxAltitude,
    HorizontalRadiusExceeded,
    InsufficientCable,
    GroundClearanceViolation,
    TensionExceeded,
}

/// Physical and safety configuration for a tethered UAV/UGV winch.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TetherWinchConfig {
    pub max_length_m: f64,
    pub min_altitude_m: f64,
    pub max_altitude_m: f64,
    pub max_horizontal_radius_m: f64,
    pub cable_linear_mass_kg_per_m: f64,
    pub cable_diameter_m: f64,
    pub max_tension_n: f64,
    pub min_ground_clearance_m: f64,
}

/// Result of evaluating cable tension, catenary sag, and spatial envelope.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TetherEvaluation {
    pub span_m: f64,
    pub tension_n: f64,
    pub catenary_sag_m: f64,
    pub lowest_cable_z_m: f64,
    pub status: EnvelopeStatus,
    pub is_safe: bool,
}
