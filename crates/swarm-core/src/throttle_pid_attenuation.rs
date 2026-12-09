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

/// Computes the piecewise-linear TPA gain multiplier in `[0.0, 1.0]`.
pub fn tpa_multiplier(throttle: f64, cfg: &TpaConfig) -> Result<f64, TpaError> {
    validate_tpa_config(cfg)?;
    if !throttle.is_finite() || !(0.0..=1.0).contains(&throttle) {
        return Err(TpaError::InvalidThrottle(throttle));
    }
    if throttle <= cfg.breakpoint || (1.0 - cfg.breakpoint) <= f64::EPSILON {
        return Ok(1.0);
    }
    let ratio = (throttle - cfg.breakpoint) / (1.0 - cfg.breakpoint);
    Ok((1.0 - cfg.rate * ratio).clamp(0.0, 1.0))
}

/// Scales PID terms using the computed TPA multiplier (D-term always, P/I optional).
pub fn apply_tpa(
    p: f64,
    i: f64,
    d: f64,
    throttle: f64,
    cfg: &TpaConfig,
) -> Result<TpaScaledTerms, TpaError> {
    if !p.is_finite() || !i.is_finite() || !d.is_finite() {
        return Err(TpaError::InvalidPidTerms);
    }
    let multiplier = tpa_multiplier(throttle, cfg)?;
    Ok(TpaScaledTerms {
        p: if cfg.apply_to_p { p * multiplier } else { p },
        i: if cfg.apply_to_i { i * multiplier } else { i },
        d: d * multiplier,
        multiplier,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn below_breakpoint_returns_unity() {
        let cfg = TpaConfig::default();
        assert!((tpa_multiplier(0.0, &cfg).unwrap() - 1.0).abs() < 1e-12);
        assert!((tpa_multiplier(0.65, &cfg).unwrap() - 1.0).abs() < 1e-12);
    }

    #[test]
    fn above_breakpoint_scales_linearly() {
        let cfg = TpaConfig {
            breakpoint: 0.5,
            rate: 0.4,
            ..Default::default()
        };
        assert!((tpa_multiplier(0.75, &cfg).unwrap() - 0.8).abs() < 1e-12);
        assert!((tpa_multiplier(1.0, &cfg).unwrap() - 0.6).abs() < 1e-12);
    }

    #[test]
    fn apply_tpa_scales_d_only_by_default_and_optional_p_i() {
        let cfg = TpaConfig {
            breakpoint: 0.5,
            rate: 0.5,
            apply_to_p: false,
            apply_to_i: false,
        };
        let s = apply_tpa(10.0, 4.0, 2.0, 1.0, &cfg).unwrap();
        assert!((s.multiplier - 0.5).abs() < 1e-12);
        assert!((s.p - 10.0).abs() < 1e-12);
        assert!((s.i - 4.0).abs() < 1e-12);
        assert!((s.d - 1.0).abs() < 1e-12);
    }

    #[test]
    fn rejects_non_finite_and_out_of_range_inputs() {
        let bad_bp = TpaConfig {
            breakpoint: f64::NAN,
            ..Default::default()
        };
        assert!(matches!(
            validate_tpa_config(&bad_bp),
            Err(TpaError::InvalidBreakpoint(_))
        ));
        let bad_rate = TpaConfig {
            rate: 1.2,
            ..Default::default()
        };
        assert_eq!(
            validate_tpa_config(&bad_rate),
            Err(TpaError::InvalidRate(1.2))
        );
        let cfg = TpaConfig::default();
        assert_eq!(
            tpa_multiplier(-0.1, &cfg),
            Err(TpaError::InvalidThrottle(-0.1))
        );
        assert_eq!(
            apply_tpa(f64::INFINITY, 1.0, 1.0, 0.5, &cfg),
            Err(TpaError::InvalidPidTerms)
        );
    }
}
