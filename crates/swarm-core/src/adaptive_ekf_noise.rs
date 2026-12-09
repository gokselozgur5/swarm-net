//! Innovation-based adaptive EKF process (Q) and measurement (R) covariance scaling.

/// Configuration for innovation-based adaptive EKF noise scaling.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AdaptiveNoiseConfig {
    /// Exponential moving average smoothing factor in (0.0, 1.0].
    pub alpha: f64,
    /// Minimum allowed covariance scale factor (> 0.0).
    pub min_scale: f64,
    /// Maximum allowed covariance scale factor (>= min_scale).
    pub max_scale: f64,
    /// Expected nominal normalized innovation squared (NIS) value (> 0.0).
    pub nominal_nis: f64,
}

impl Default for AdaptiveNoiseConfig {
    fn default() -> Self {
        Self {
            alpha: 0.2,
            min_scale: 0.25,
            max_scale: 16.0,
            nominal_nis: 1.0,
        }
    }
}

/// Mutable state for adaptive Q and R covariance scaling.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AdaptiveNoiseState {
    pub q_scale: f64,
    pub r_scale: f64,
    pub ema_nis: f64,
}

impl Default for AdaptiveNoiseState {
    fn default() -> Self {
        Self {
            q_scale: 1.0,
            r_scale: 1.0,
            ema_nis: 1.0,
        }
    }
}

/// Validates configuration parameters, returning `Err` on non-finite or out-of-range values.
pub fn validate_config(cfg: &AdaptiveNoiseConfig) -> Result<(), &'static str> {
    if !cfg.alpha.is_finite() || cfg.alpha <= 0.0 || cfg.alpha > 1.0 {
        return Err("alpha must be finite and in (0, 1]");
    }
    if !cfg.min_scale.is_finite() || cfg.min_scale <= 0.0 {
        return Err("min_scale must be finite and > 0");
    }
    if !cfg.max_scale.is_finite() || cfg.max_scale < cfg.min_scale {
        return Err("max_scale must be finite and >= min_scale");
    }
    if !cfg.nominal_nis.is_finite() || cfg.nominal_nis <= 0.0 {
        return Err("nominal_nis must be finite and > 0");
    }
    Ok(())
}
