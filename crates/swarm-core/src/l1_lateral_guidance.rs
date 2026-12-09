//! Park-Deyst-How nonlinear L1 lateral path-following guidance controller.

use core::f64::consts::PI;

pub const GRAVITY_MPS2: f64 = 9.80665;

/// Errors returned by L1 lateral guidance validation and evaluation.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum L1GuidanceError {
    InvalidPeriod,
    InvalidDamping,
    InvalidGroundspeed,
    InvalidBankLimit,
    InvalidLookaheadMin,
    NonFiniteInput,
    DegenerateSegment,
}

/// Configuration for the nonlinear L1 lateral guidance controller.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct L1GuidanceConfig {
    pub period_sec: f64,
    pub damping: f64,
    pub min_l1_m: f64,
    pub max_bank_rad: f64,
}

impl Default for L1GuidanceConfig {
    fn default() -> Self {
        Self {
            period_sec: 18.0,
            damping: 0.75,
            min_l1_m: 15.0,
            max_bank_rad: PI / 4.0,
        }
    }
}

/// Output command from L1 lateral guidance evaluation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct L1GuidanceCommand {
    pub l1_dist_m: f64,
    pub eta_rad: f64,
    pub lateral_accel_mps2: f64,
    pub bank_angle_rad: f64,
}

/// Validates controller configuration parameters.
pub fn validate_config(cfg: &L1GuidanceConfig) -> Result<(), L1GuidanceError> {
    if !cfg.period_sec.is_finite() || cfg.period_sec <= 0.0 {
        return Err(L1GuidanceError::InvalidPeriod);
    }
    if !cfg.damping.is_finite() || cfg.damping <= 0.0 {
        return Err(L1GuidanceError::InvalidDamping);
    }
    if !cfg.min_l1_m.is_finite() || cfg.min_l1_m <= 0.0 {
        return Err(L1GuidanceError::InvalidLookaheadMin);
    }
    if !cfg.max_bank_rad.is_finite() || cfg.max_bank_rad <= 0.0 || cfg.max_bank_rad >= PI / 2.0 {
        return Err(L1GuidanceError::InvalidBankLimit);
    }
    Ok(())
}
