//! Fixed-wing bank-angle load-factor stall speed calculator and envelope protector.

/// Configuration for fixed-wing stall envelope protection.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StallEnvelopeConfig {
    /// Level-flight (1g) stall speed in meters per second.
    pub stall_speed_1g_mps: f64,
    /// Safety margin factor applied to accelerated stall speed (e.g. 1.25).
    pub safety_factor: f64,
    /// Maximum allowed bank angle magnitude in radians (must be < pi/2).
    pub max_bank_rad: f64,
}

impl Default for StallEnvelopeConfig {
    fn default() -> Self {
        Self {
            stall_speed_1g_mps: 12.0,
            safety_factor: 1.25,
            max_bank_rad: std::f64::consts::FRAC_PI_3,
        }
    }
}

/// Result of evaluating the current airspeed against the bank-angle stall envelope.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StallEnvelopeStatus {
    /// Load factor n = 1 / cos(bank_rad).
    pub load_factor: f64,
    /// Accelerated stall speed V_s_bank = V_s0 * sqrt(n) in m/s.
    pub stall_speed_mps: f64,
    /// Minimum safe airspeed V_min = safety_factor * V_s_bank in m/s.
    pub min_safe_airspeed_mps: f64,
    /// Airspeed margin (airspeed - min_safe_airspeed) in m/s.
    pub margin_mps: f64,
    /// True if airspeed is below min_safe_airspeed_mps.
    pub in_envelope_violation: bool,
}

/// Validation errors for stall envelope inputs and configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StallEnvelopeError {
    NonFiniteInput,
    InvalidStallSpeed,
    InvalidSafetyFactor,
    InvalidMaxBank,
    BankExceedsLimit,
    NegativeAirspeed,
}
