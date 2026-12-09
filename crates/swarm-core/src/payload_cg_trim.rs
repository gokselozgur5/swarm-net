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

/// Computes CG shift and pitch/roll trim moments after payload attachment or release.
pub fn compute_cg_trim(
    base_mass_kg: f64,
    base_cg_m: [f64; 3],
    payload_mass_kg: f64,
    payload_pos_m: [f64; 3],
    cfg: CgTrimConfig,
) -> Result<CgShiftResult, CgTrimError> {
    validate_config(cfg)?;
    if !base_mass_kg.is_finite() || !payload_mass_kg.is_finite() {
        return Err(CgTrimError::NonFiniteInput);
    }
    if base_mass_kg <= 0.0 || payload_mass_kg < 0.0 {
        return Err(CgTrimError::InvalidMass);
    }
    validate_finite3(base_cg_m)?;
    validate_finite3(payload_pos_m)?;

    let total_mass_kg = base_mass_kg + payload_mass_kg;
    let inv_mass = 1.0 / total_mass_kg;
    let cg_offset_xyz_m = [
        (payload_mass_kg * (payload_pos_m[0] - base_cg_m[0])) * inv_mass,
        (payload_mass_kg * (payload_pos_m[1] - base_cg_m[1])) * inv_mass,
        (payload_mass_kg * (payload_pos_m[2] - base_cg_m[2])) * inv_mass,
    ];

    let weight_n = total_mass_kg * cfg.gravity_mps2;
    let raw_pitch = weight_n * cg_offset_xyz_m[0];
    let raw_roll = weight_n * cg_offset_xyz_m[1];
    let max_m = cfg.max_trim_moment_nm;
    let saturated = raw_pitch.abs() > max_m || raw_roll.abs() > max_m;

    Ok(CgShiftResult {
        total_mass_kg,
        cg_offset_xyz_m,
        pitch_trim_nm: raw_pitch.clamp(-max_m, max_m),
        roll_trim_nm: raw_roll.clamp(-max_m, max_m),
        saturated,
    })
}
