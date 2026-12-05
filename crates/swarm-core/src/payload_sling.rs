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

impl Default for PayloadSlingConfig {
    fn default() -> Self {
        Self {
            cable_length_m: 4.0,
            payload_mass_kg: 2.5,
            damping_angle_gain: 1.8,
            damping_rate_gain: 0.9,
            max_accel_cmd_mps2: 6.0,
            max_swing_angle_rad: 0.45,
            warning_swing_ratio: 0.75,
            min_tension_n: 2.0,
            max_tension_n: 120.0,
            gravity_mps2: 9.80665,
        }
    }
}

impl PayloadSlingConfig {
    /// Validates physical bounds and controller gain settings.
    pub fn validate(&self) -> Result<(), PayloadSlingError> {
        let pos = [
            self.cable_length_m,
            self.payload_mass_kg,
            self.max_accel_cmd_mps2,
            self.max_swing_angle_rad,
            self.max_tension_n,
            self.gravity_mps2,
        ];
        if pos.iter().any(|v| !v.is_finite() || *v <= 0.0) {
            return Err(PayloadSlingError::InvalidConfig("non-positive or non-finite bound"));
        }
        if ![self.damping_angle_gain, self.damping_rate_gain, self.min_tension_n]
            .iter()
            .all(|v| v.is_finite() && *v >= 0.0)
        {
            return Err(PayloadSlingError::InvalidConfig("negative or non-finite gain/tension"));
        }
        if !self.warning_swing_ratio.is_finite() || !(0.0..=1.0).contains(&self.warning_swing_ratio) {
            return Err(PayloadSlingError::InvalidConfig("warning_swing_ratio must be in [0, 1]"));
        }
        if self.min_tension_n >= self.max_tension_n {
            return Err(PayloadSlingError::InvalidConfig("min_tension_n must be < max_tension_n"));
        }
        Ok(())
    }
}

/// Two-axis pendulum swing angles (rad) and angular rates (rad/s).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct SlingState {
    pub angle_x_rad: f64,
    pub angle_y_rad: f64,
    pub rate_x_rps: f64,
    pub rate_y_rps: f64,
}

impl SlingState {
    /// Validates that all state components are finite.
    pub fn validate(&self) -> Result<(), PayloadSlingError> {
        let vals = [self.angle_x_rad, self.angle_y_rad, self.rate_x_rps, self.rate_y_rps];
        if vals.iter().any(|v| !v.is_finite()) {
            return Err(PayloadSlingError::NonFiniteInput);
        }
        Ok(())
    }

    /// Returns total swing deflection magnitude in radians.
    pub fn total_angle_rad(&self) -> f64 {
        self.angle_x_rad.hypot(self.angle_y_rad)
    }

    /// Returns total angular rate magnitude in rad/s.
    pub fn total_rate_rps(&self) -> f64 {
        self.rate_x_rps.hypot(self.rate_y_rps)
    }
}

/// Carrier horizontal acceleration command (m/s^2) to damp payload swing.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SlingDampingCommand {
    pub accel_x_mps2: f64,
    pub accel_y_mps2: f64,
    pub saturated: bool,
}

/// Result of evaluating slung cable tension and swing envelope safety.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SlingEnvelopeEvaluation {
    pub total_angle_rad: f64,
    pub tension_n: f64,
    pub status: SlingEnvelopeStatus,
    pub is_safe: bool,
}
