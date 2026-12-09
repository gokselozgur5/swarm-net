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

/// Predict loaded terminal voltage under burst current and compute safe throttle cap.
pub fn predict_sag(
    resting_voltage_v: f64,
    burst_current_a: f64,
    cfg: &SagConfig,
) -> Result<SagPrediction, SagError> {
    validate_config(cfg)?;
    if !resting_voltage_v.is_finite() || !burst_current_a.is_finite() {
        return Err(SagError::NonFinite);
    }
    if resting_voltage_v < 0.0 || burst_current_a < 0.0 {
        return Err(SagError::NegativeInput);
    }
    let min_pack_v = cfg.min_cell_v * f64::from(cfg.cell_count);
    let effective_r = cfg.internal_resistance_ohm * cfg.sag_gain;
    let voltage_drop_v = (burst_current_a * effective_r).min(resting_voltage_v);
    let predicted_voltage_v = (resting_voltage_v - voltage_drop_v).max(0.0);
    let headroom_v = (resting_voltage_v - min_pack_v).max(0.0);
    let max_safe_current = if effective_r > 0.0 {
        headroom_v / effective_r
    } else {
        cfg.max_burst_current_a
    };
    let safe_throttle_cap = if headroom_v <= 0.0 {
        0.0
    } else {
        (max_safe_current / cfg.max_burst_current_a).clamp(0.0, 1.0)
    };
    Ok(SagPrediction {
        predicted_voltage_v,
        voltage_drop_v,
        safe_throttle_cap,
        brownout_risk: predicted_voltage_v < min_pack_v,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn nominal_burst_no_brownout() {
        let cfg = SagConfig::default();
        let pred = predict_sag(22.2, 40.0, &cfg).unwrap();
        assert!((pred.voltage_drop_v - 1.0).abs() < 1e-9);
        assert!((pred.predicted_voltage_v - 21.2).abs() < 1e-9);
        assert!(!pred.brownout_risk);
        assert!((pred.safe_throttle_cap - 1.0).abs() < 1e-9);
    }

    #[test]
    fn heavy_burst_triggers_brownout_and_caps_throttle() {
        let cfg = SagConfig::default();
        let pred = predict_sag(20.6, 80.0, &cfg).unwrap();
        assert!((pred.predicted_voltage_v - 18.6).abs() < 1e-9);
        assert!(pred.brownout_risk);
        assert!((pred.safe_throttle_cap - 0.4).abs() < 1e-9);
    }

    #[test]
    fn rejects_non_finite_and_negative_inputs() {
        let cfg = SagConfig::default();
        assert_eq!(predict_sag(f64::NAN, 10.0, &cfg), Err(SagError::NonFinite));
        assert_eq!(
            predict_sag(22.0, f64::INFINITY, &cfg),
            Err(SagError::NonFinite)
        );
        assert_eq!(predict_sag(-1.0, 10.0, &cfg), Err(SagError::NegativeInput));
        assert_eq!(predict_sag(22.0, -5.0, &cfg), Err(SagError::NegativeInput));
    }

    #[test]
    fn rejects_invalid_config() {
        let mut cfg = SagConfig::default();
        cfg.cell_count = 0;
        assert_eq!(predict_sag(22.0, 10.0, &cfg), Err(SagError::InvalidConfig));
    }
}
