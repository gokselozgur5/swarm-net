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
