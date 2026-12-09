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

fn validate_config(cfg: &StallEnvelopeConfig) -> Result<(), StallEnvelopeError> {
    if !cfg.stall_speed_1g_mps.is_finite()
        || !cfg.safety_factor.is_finite()
        || !cfg.max_bank_rad.is_finite()
    {
        return Err(StallEnvelopeError::NonFiniteInput);
    }
    if cfg.stall_speed_1g_mps <= 0.0 {
        return Err(StallEnvelopeError::InvalidStallSpeed);
    }
    if cfg.safety_factor < 1.0 {
        return Err(StallEnvelopeError::InvalidSafetyFactor);
    }
    if cfg.max_bank_rad < 0.0 || cfg.max_bank_rad >= std::f64::consts::FRAC_PI_2 {
        return Err(StallEnvelopeError::InvalidMaxBank);
    }
    Ok(())
}

/// Evaluates bank-angle load factor, accelerated stall speed, and airspeed margin.
pub fn evaluate_stall_envelope(
    cfg: &StallEnvelopeConfig,
    airspeed_mps: f64,
    bank_rad: f64,
) -> Result<StallEnvelopeStatus, StallEnvelopeError> {
    validate_config(cfg)?;
    if !airspeed_mps.is_finite() || !bank_rad.is_finite() {
        return Err(StallEnvelopeError::NonFiniteInput);
    }
    if airspeed_mps < 0.0 {
        return Err(StallEnvelopeError::NegativeAirspeed);
    }
    if bank_rad.abs() > cfg.max_bank_rad {
        return Err(StallEnvelopeError::BankExceedsLimit);
    }
    let load_factor = 1.0 / bank_rad.cos();
    let stall_speed_mps = cfg.stall_speed_1g_mps * load_factor.sqrt();
    let min_safe_airspeed_mps = cfg.safety_factor * stall_speed_mps;
    let margin_mps = airspeed_mps - min_safe_airspeed_mps;
    Ok(StallEnvelopeStatus {
        load_factor,
        stall_speed_mps,
        min_safe_airspeed_mps,
        margin_mps,
        in_envelope_violation: margin_mps < 0.0,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn level_flight_matches_1g_stall_speed() {
        let cfg = StallEnvelopeConfig::default();
        let st = evaluate_stall_envelope(&cfg, 20.0, 0.0).unwrap();
        assert!((st.load_factor - 1.0).abs() < 1e-9);
        assert!((st.stall_speed_mps - 12.0).abs() < 1e-9);
        assert!((st.min_safe_airspeed_mps - 15.0).abs() < 1e-9);
        assert!(!st.in_envelope_violation);
    }

    #[test]
    fn sixty_deg_bank_doubles_load_factor_and_triggers_violation() {
        let cfg = StallEnvelopeConfig::default();
        let bank_60 = std::f64::consts::FRAC_PI_3;
        let st = evaluate_stall_envelope(&cfg, 20.0, bank_60).unwrap();
        assert!((st.load_factor - 2.0).abs() < 1e-9);
        assert!((st.stall_speed_mps - 12.0 * 2.0_f64.sqrt()).abs() < 1e-9);
        assert!(st.in_envelope_violation);
    }

    #[test]
    fn rejects_non_finite_and_out_of_bounds_inputs() {
        let cfg = StallEnvelopeConfig::default();
        assert_eq!(
            evaluate_stall_envelope(&cfg, f64::NAN, 0.0),
            Err(StallEnvelopeError::NonFiniteInput)
        );
        assert_eq!(
            evaluate_stall_envelope(&cfg, -1.0, 0.0),
            Err(StallEnvelopeError::NegativeAirspeed)
        );
        assert_eq!(
            evaluate_stall_envelope(&cfg, 20.0, 1.3),
            Err(StallEnvelopeError::BankExceedsLimit)
        );
    }
}
