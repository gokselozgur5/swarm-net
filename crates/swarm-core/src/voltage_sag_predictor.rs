//! High-C burst discharge LiPo voltage sag predictor and throttle ceiling limiter.

use std::fmt;

/// Configuration for LiPo pack voltage sag prediction.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SagConfig {
    pub cell_count: u8,
    pub min_cell_v: f64,
    pub internal_resistance_ohm: f64,
    pub max_burst_current_a: f64,
    pub sag_gain: f64,
}

impl Default for SagConfig {
    fn default() -> Self {
        Self {
            cell_count: 6,
            min_cell_v: 3.3,
            internal_resistance_ohm: 0.025,
            max_burst_current_a: 80.0,
            sag_gain: 1.0,
        }
    }
}

/// Predicted loaded terminal voltage and safe throttle ceiling.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SagPrediction {
    pub predicted_voltage_v: f64,
    pub voltage_drop_v: f64,
    pub safe_throttle_cap: f64,
    pub brownout_risk: bool,
}

/// Validation error for sag prediction inputs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SagError {
    NonFinite,
    InvalidConfig,
    NegativeInput,
}

impl fmt::Display for SagError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NonFinite => write!(f, "input must be finite"),
            Self::InvalidConfig => write!(f, "invalid sag configuration"),
            Self::NegativeInput => write!(f, "input must be non-negative"),
        }
    }
}

impl std::error::Error for SagError {}

pub(crate) fn validate_config(cfg: &SagConfig) -> Result<(), SagError> {
    let vals = [
        cfg.min_cell_v,
        cfg.internal_resistance_ohm,
        cfg.max_burst_current_a,
        cfg.sag_gain,
    ];
    if vals.iter().any(|v| !v.is_finite()) {
        return Err(SagError::NonFinite);
    }
    if cfg.cell_count == 0
        || cfg.min_cell_v <= 0.0
        || cfg.internal_resistance_ohm < 0.0
        || cfg.max_burst_current_a <= 0.0
        || cfg.sag_gain < 0.0
    {
        return Err(SagError::InvalidConfig);
    }
    Ok(())
}
