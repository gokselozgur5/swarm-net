//! Angle-of-attack stall margin tracker and pitch-down envelope limiter.

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StallLevel {
    Normal,
    Warning,
    Critical,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AoaConfig {
    pub warn_aoa_deg: f64,
    pub crit_aoa_deg: f64,
    pub max_pitch_up_deg: f64,
    pub pitch_down_override_deg: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AoaError {
    NonFiniteInput,
    InvalidThresholds,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AoaLimiterOutput {
    pub aoa_deg: f64,
    pub stall_margin_deg: f64,
    pub level: StallLevel,
    pub clamped_pitch_deg: f64,
}

/// Validates AoA stall thresholds and pitch limits.
pub fn validate_config(cfg: &AoaConfig) -> Result<(), AoaError> {
    let vals = [
        cfg.warn_aoa_deg,
        cfg.crit_aoa_deg,
        cfg.max_pitch_up_deg,
        cfg.pitch_down_override_deg,
    ];
    if vals.iter().any(|v| !v.is_finite()) {
        return Err(AoaError::NonFiniteInput);
    }
    if cfg.warn_aoa_deg >= cfg.crit_aoa_deg || cfg.pitch_down_override_deg > cfg.max_pitch_up_deg {
        return Err(AoaError::InvalidThresholds);
    }
    Ok(())
}

/// Estimates angle of attack (degrees) from body-frame forward and downward airspeed.
pub fn estimate_aoa_deg(vx_mps: f64, vz_mps: f64) -> Result<f64, AoaError> {
    if !vx_mps.is_finite() || !vz_mps.is_finite() {
        return Err(AoaError::NonFiniteInput);
    }
    if vx_mps <= 0.0 {
        return Err(AoaError::InvalidThresholds);
    }
    Ok(vz_mps.atan2(vx_mps).to_degrees())
}

/// Evaluates stall margin and clamps pitch-up commands to protect the flight envelope.
pub fn evaluate_aoa_limiter(
    aoa_deg: f64,
    pitch_cmd_deg: f64,
    cfg: &AoaConfig,
) -> Result<AoaLimiterOutput, AoaError> {
    validate_config(cfg)?;
    if !aoa_deg.is_finite() || !pitch_cmd_deg.is_finite() {
        return Err(AoaError::NonFiniteInput);
    }
    let stall_margin_deg = cfg.crit_aoa_deg - aoa_deg;
    let level = if aoa_deg >= cfg.crit_aoa_deg {
        StallLevel::Critical
    } else if aoa_deg >= cfg.warn_aoa_deg {
        StallLevel::Warning
    } else {
        StallLevel::Normal
    };
    let max_allowed = match level {
        StallLevel::Critical => cfg.pitch_down_override_deg,
        StallLevel::Warning => cfg.max_pitch_up_deg * 0.5,
        StallLevel::Normal => cfg.max_pitch_up_deg,
    };
    Ok(AoaLimiterOutput {
        aoa_deg,
        stall_margin_deg,
        level,
        clamped_pitch_deg: pitch_cmd_deg.min(max_allowed),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn default_cfg() -> AoaConfig {
        AoaConfig {
            warn_aoa_deg: 10.0,
            crit_aoa_deg: 14.0,
            max_pitch_up_deg: 20.0,
            pitch_down_override_deg: -5.0,
        }
    }

    #[test]
    fn nominal_warning_and_critical_clamp() {
        let cfg = default_cfg();
        let nom = evaluate_aoa_limiter(5.0, 15.0, &cfg).unwrap();
        assert_eq!(nom.level, StallLevel::Normal);
        assert_eq!(nom.clamped_pitch_deg, 15.0);
        let warn = evaluate_aoa_limiter(11.0, 15.0, &cfg).unwrap();
        assert_eq!(warn.level, StallLevel::Warning);
        assert_eq!(warn.clamped_pitch_deg, 10.0);
        let crit = evaluate_aoa_limiter(15.0, 15.0, &cfg).unwrap();
        assert_eq!(crit.level, StallLevel::Critical);
        assert_eq!(crit.clamped_pitch_deg, -5.0);
    }

    #[test]
    fn guards_reject_nan_and_invalid_thresholds() {
        let mut cfg = default_cfg();
        assert_eq!(
            evaluate_aoa_limiter(f64::NAN, 0.0, &cfg),
            Err(AoaError::NonFiniteInput)
        );
        cfg.warn_aoa_deg = 15.0;
        assert_eq!(validate_config(&cfg), Err(AoaError::InvalidThresholds));
        assert!(estimate_aoa_deg(20.0, 0.0).unwrap().abs() < 1e-9);
        assert_eq!(estimate_aoa_deg(0.0, 1.0), Err(AoaError::InvalidThresholds));
    }
}
