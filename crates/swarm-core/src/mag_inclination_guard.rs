#[derive(Debug, Clone, Copy, PartialEq)]
pub enum MagGuardError {
    InvalidSample,
    InvalidConfig,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MagSample {
    pub bx: f64,
    pub by: f64,
    pub bz: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MagGuardConfig {
    pub ref_norm_ut: f64,
    pub max_norm_rel_dev: f64,
    pub ref_dip_deg: f64,
    pub max_dip_dev_deg: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MagGuardResult {
    pub norm_ut: f64,
    pub dip_deg: f64,
    pub norm_rel_dev: f64,
    pub dip_dev_deg: f64,
    pub is_emi_anomaly: bool,
}

pub fn validate_config(cfg: &MagGuardConfig) -> Result<(), MagGuardError> {
    let vals = [
        cfg.ref_norm_ut,
        cfg.max_norm_rel_dev,
        cfg.ref_dip_deg,
        cfg.max_dip_dev_deg,
    ];
    if vals.iter().any(|v| !v.is_finite())
        || cfg.ref_norm_ut <= 0.0
        || cfg.max_norm_rel_dev < 0.0
        || cfg.max_dip_dev_deg < 0.0
        || cfg.ref_dip_deg.abs() > 90.0
    {
        return Err(MagGuardError::InvalidConfig);
    }
    Ok(())
}

pub fn validate_sample(sample: &MagSample) -> Result<(), MagGuardError> {
    if !sample.bx.is_finite() || !sample.by.is_finite() || !sample.bz.is_finite() {
        return Err(MagGuardError::InvalidSample);
    }
    Ok(())
}
