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

/// Computes mean normalized innovation squared (NIS) from innovation and diagonal S.
pub fn compute_nis(innovation: &[f64], s_diag: &[f64]) -> Option<f64> {
    if innovation.is_empty() || innovation.len() != s_diag.len() {
        return None;
    }
    let mut sum = 0.0;
    for (&y, &s) in innovation.iter().zip(s_diag.iter()) {
        if !y.is_finite() || !s.is_finite() || s <= 0.0 {
            return None;
        }
        sum += (y * y) / s;
    }
    let nis = sum / (innovation.len() as f64);
    nis.is_finite().then_some(nis)
}

/// Updates adaptive Q and R scale factors from a measured NIS value.
pub fn update_adaptive_noise(
    state: &mut AdaptiveNoiseState,
    cfg: &AdaptiveNoiseConfig,
    nis: f64,
) -> Result<(f64, f64), &'static str> {
    validate_config(cfg)?;
    if !nis.is_finite() || nis < 0.0 {
        return Err("nis must be finite and >= 0");
    }
    state.ema_nis = cfg.alpha * nis + (1.0 - cfg.alpha) * state.ema_nis;
    let ratio = state.ema_nis / cfg.nominal_nis;
    state.r_scale = ratio.clamp(cfg.min_scale, cfg.max_scale);
    state.q_scale = ratio.sqrt().clamp(cfg.min_scale, cfg.max_scale);
    Ok((state.q_scale, state.r_scale))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_validate_config_rejects_invalid() {
        let mut cfg = AdaptiveNoiseConfig::default();
        assert!(validate_config(&cfg).is_ok());
        cfg.alpha = 0.0;
        assert!(validate_config(&cfg).is_err());
        cfg = AdaptiveNoiseConfig {
            min_scale: -0.5,
            ..Default::default()
        };
        assert!(validate_config(&cfg).is_err());
        cfg = AdaptiveNoiseConfig {
            nominal_nis: f64::NAN,
            ..Default::default()
        };
        assert!(validate_config(&cfg).is_err());
    }

    #[test]
    fn test_compute_nis_and_guards() {
        assert_eq!(compute_nis(&[], &[]), None);
        assert_eq!(compute_nis(&[1.0], &[1.0, 2.0]), None);
        assert_eq!(compute_nis(&[1.0], &[0.0]), None);
        assert_eq!(compute_nis(&[f64::NAN], &[1.0]), None);
        let nis = compute_nis(&[2.0, 1.0], &[4.0, 1.0]).unwrap();
        assert!((nis - 1.0).abs() < 1e-12);
    }

    #[test]
    fn test_update_adaptive_noise_scales_and_clamps() {
        let cfg = AdaptiveNoiseConfig::default();
        let mut state = AdaptiveNoiseState::default();
        assert!(update_adaptive_noise(&mut state, &cfg, -1.0).is_err());
        assert!(update_adaptive_noise(&mut state, &cfg, f64::INFINITY).is_err());
        for _ in 0..30 {
            update_adaptive_noise(&mut state, &cfg, 100.0).unwrap();
        }
        assert_eq!(state.r_scale, cfg.max_scale);
        assert!(state.q_scale > 1.0 && state.q_scale <= cfg.max_scale);
    }
}
