//! LiPo battery State-of-Health (SoH), cycle degradation, and internal-resistance estimator.

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BatterySohConfig {
    pub rated_capacity_mah: f64,
    pub nominal_rint_mohm: f64,
    pub eol_soh_threshold: f64,
    pub cycle_fade_rate: f64,
    pub rint_growth_per_cycle: f64,
}

impl Default for BatterySohConfig {
    fn default() -> Self {
        Self {
            rated_capacity_mah: 5000.0,
            nominal_rint_mohm: 12.0,
            eol_soh_threshold: 0.80,
            cycle_fade_rate: 0.0005,
            rint_growth_per_cycle: 0.002,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BatterySohEstimate {
    pub soh_capacity: f64,
    pub soh_rint: f64,
    pub soh_combined: f64,
    pub estimated_rint_mohm: f64,
    pub end_of_life: bool,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum BatterySohError {
    InvalidConfig(&'static str),
    InvalidInput(&'static str),
}

pub fn validate_finite_non_negative(val: f64, name: &'static str) -> Result<f64, BatterySohError> {
    if !val.is_finite() || val < 0.0 {
        return Err(BatterySohError::InvalidInput(name));
    }
    Ok(val)
}

pub fn validate_finite_positive(val: f64, name: &'static str) -> Result<f64, BatterySohError> {
    if !val.is_finite() || val <= 0.0 {
        return Err(BatterySohError::InvalidConfig(name));
    }
    Ok(val)
}
