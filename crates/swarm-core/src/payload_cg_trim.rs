//! Center-of-gravity shift and pitch/roll trim moment compensator.

/// Configuration for CG shift and trim moment computation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CgTrimConfig {
    pub gravity_mps2: f64,
    pub max_trim_moment_nm: f64,
}

impl Default for CgTrimConfig {
    fn default() -> Self {
        Self {
            gravity_mps2: 9.80665,
            max_trim_moment_nm: 50.0,
        }
    }
}

/// Errors returned when CG trim inputs or config are invalid.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CgTrimError {
    NonFiniteInput,
    InvalidMass,
    InvalidConfig,
}

/// Resulting CG offset and required pitch/roll trim moments.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CgShiftResult {
    pub total_mass_kg: f64,
    pub cg_offset_xyz_m: [f64; 3],
    pub pitch_trim_nm: f64,
    pub roll_trim_nm: f64,
    pub saturated: bool,
}

pub(crate) fn validate_finite3(v: [f64; 3]) -> Result<(), CgTrimError> {
    if v.iter().all(|x| x.is_finite()) {
        Ok(())
    } else {
        Err(CgTrimError::NonFiniteInput)
    }
}

pub(crate) fn validate_config(cfg: CgTrimConfig) -> Result<(), CgTrimError> {
    if !cfg.gravity_mps2.is_finite()
        || !cfg.max_trim_moment_nm.is_finite()
        || cfg.gravity_mps2 <= 0.0
        || cfg.max_trim_moment_nm <= 0.0
    {
        return Err(CgTrimError::InvalidConfig);
    }
    Ok(())
}
