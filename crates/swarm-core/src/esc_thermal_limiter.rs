//! ESC MOSFET junction temperature estimator and current-throttle limiter.

/// Configuration for the ESC MOSFET thermal model and current limiter.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EscThermalConfig {
    pub r_ds_on_ohm: f64,
    pub r_th_ja_c_per_w: f64,
    pub c_th_j_per_c: f64,
    pub t_derate_start_c: f64,
    pub t_cutoff_c: f64,
    pub t_recover_c: f64,
    pub max_current_a: f64,
}

/// Errors returned when validating ESC thermal configuration or inputs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EscThermalError {
    InvalidParameter,
    InvalidThresholdOrder,
}

/// Estimates MOSFET junction temperature and computes current throttle limits.
#[derive(Debug, Clone, PartialEq)]
pub struct EscThermalLimiter {
    config: EscThermalConfig,
    junction_temp_c: f64,
    cutoff_active: bool,
}

impl EscThermalLimiter {
    /// Creates a new limiter after validating finite positive parameters and thresholds.
    pub fn new(config: EscThermalConfig, ambient_temp_c: f64) -> Result<Self, EscThermalError> {
        let params = [
            config.r_ds_on_ohm,
            config.r_th_ja_c_per_w,
            config.c_th_j_per_c,
            config.max_current_a,
        ];
        if params.iter().any(|v| !v.is_finite() || *v <= 0.0) || !ambient_temp_c.is_finite() {
            return Err(EscThermalError::InvalidParameter);
        }
        if !config.t_derate_start_c.is_finite()
            || !config.t_cutoff_c.is_finite()
            || !config.t_recover_c.is_finite()
            || config.t_recover_c >= config.t_cutoff_c
            || config.t_derate_start_c >= config.t_cutoff_c
        {
            return Err(EscThermalError::InvalidThresholdOrder);
        }
        Ok(Self {
            config,
            junction_temp_c: ambient_temp_c,
            cutoff_active: ambient_temp_c >= config.t_cutoff_c,
        })
    }
}
