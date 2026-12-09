/// Configuration for piecewise-linear Throttle PID Attenuation (TPA).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TpaConfig {
    pub breakpoint: f64,
    pub rate: f64,
    pub apply_to_p: bool,
    pub apply_to_i: bool,
}

impl Default for TpaConfig {
    fn default() -> Self {
        Self {
            breakpoint: 0.65,
            rate: 0.35,
            apply_to_p: false,
            apply_to_i: false,
        }
    }
}

/// Errors returned by TPA validation and scaling.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum TpaError {
    InvalidBreakpoint(f64),
    InvalidRate(f64),
    InvalidThrottle(f64),
    InvalidPidTerms,
}

/// Scaled PID terms alongside the computed TPA gain multiplier.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TpaScaledTerms {
    pub p: f64,
    pub i: f64,
    pub d: f64,
    pub multiplier: f64,
}

/// Validates TPA configuration parameters against NaN, Inf, and `[0.0, 1.0]` bounds.
pub fn validate_tpa_config(cfg: &TpaConfig) -> Result<(), TpaError> {
    if !cfg.breakpoint.is_finite() || !(0.0..=1.0).contains(&cfg.breakpoint) {
        return Err(TpaError::InvalidBreakpoint(cfg.breakpoint));
    }
    if !cfg.rate.is_finite() || !(0.0..=1.0).contains(&cfg.rate) {
        return Err(TpaError::InvalidRate(cfg.rate));
    }
    Ok(())
}
