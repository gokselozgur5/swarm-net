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

impl Default for TetherWinchConfig {
    fn default() -> Self {
        Self {
            max_length_m: 120.0,
            min_altitude_m: 3.0,
            max_altitude_m: 100.0,
            max_horizontal_radius_m: 60.0,
            cable_linear_mass_kg_per_m: 0.045,
            cable_diameter_m: 0.006,
            max_tension_n: 450.0,
            min_ground_clearance_m: 1.5,
        }
    }
}

impl TetherWinchConfig {
    /// Validates physical bounds and finite configuration values.
    pub fn validate(&self) -> Result<(), TetherWinchError> {
        let positive = [
            self.max_length_m,
            self.min_altitude_m,
            self.max_altitude_m,
            self.max_horizontal_radius_m,
            self.cable_linear_mass_kg_per_m,
            self.cable_diameter_m,
            self.max_tension_n,
        ];
        if positive.iter().any(|v| !v.is_finite() || *v <= 0.0)
            || !self.min_ground_clearance_m.is_finite()
            || self.min_ground_clearance_m < 0.0
        {
            return Err(TetherWinchError::InvalidConfig("non-finite or non-positive bound"));
        }
        if self.min_altitude_m >= self.max_altitude_m {
            return Err(TetherWinchError::InvalidConfig("min_altitude_m must be < max_altitude_m"));
        }
        if self.max_altitude_m > self.max_length_m {
            return Err(TetherWinchError::InvalidConfig("max_altitude_m exceeds max_length_m"));
        }
        Ok(())
    }
}
