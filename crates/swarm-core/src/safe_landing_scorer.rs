//! Landing-zone suitability scorer combining slope, roughness, clearance, and distance.

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LandingZoneCandidate {
    pub id: u64,
    pub slope_deg: f64,
    pub roughness_m: f64,
    pub clearance_m: f64,
    pub distance_m: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LandingScorerConfig {
    pub max_slope_deg: f64,
    pub max_roughness_m: f64,
    pub min_clearance_m: f64,
    pub max_distance_m: f64,
    pub slope_weight: f64,
    pub roughness_weight: f64,
    pub clearance_weight: f64,
    pub distance_weight: f64,
}

impl Default for LandingScorerConfig {
    fn default() -> Self {
        Self {
            max_slope_deg: 15.0,
            max_roughness_m: 0.3,
            min_clearance_m: 2.0,
            max_distance_m: 500.0,
            slope_weight: 0.35,
            roughness_weight: 0.25,
            clearance_weight: 0.25,
            distance_weight: 0.15,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LandingScore {
    pub id: u64,
    pub score: f64,
    pub feasible: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LandingScorerError {
    InvalidValue(&'static str),
    EmptyCandidates,
}

pub fn validate_non_negative(val: f64, name: &'static str) -> Result<(), LandingScorerError> {
    if !val.is_finite() || val < 0.0 {
        return Err(LandingScorerError::InvalidValue(name));
    }
    Ok(())
}

pub fn validate_positive(val: f64, name: &'static str) -> Result<(), LandingScorerError> {
    if !val.is_finite() || val <= 0.0 {
        return Err(LandingScorerError::InvalidValue(name));
    }
    Ok(())
}

pub fn validate_config(cfg: &LandingScorerConfig) -> Result<(), LandingScorerError> {
    validate_positive(cfg.max_slope_deg, "max_slope_deg")?;
    validate_positive(cfg.max_roughness_m, "max_roughness_m")?;
    validate_non_negative(cfg.min_clearance_m, "min_clearance_m")?;
    validate_positive(cfg.max_distance_m, "max_distance_m")?;
    validate_non_negative(cfg.slope_weight, "slope_weight")?;
    validate_non_negative(cfg.roughness_weight, "roughness_weight")?;
    validate_non_negative(cfg.clearance_weight, "clearance_weight")?;
    validate_non_negative(cfg.distance_weight, "distance_weight")?;
    let total = cfg.slope_weight + cfg.roughness_weight + cfg.clearance_weight + cfg.distance_weight;
    validate_positive(total, "weight_sum")
}

pub fn validate_candidate(c: &LandingZoneCandidate) -> Result<(), LandingScorerError> {
    validate_non_negative(c.slope_deg, "slope_deg")?;
    validate_non_negative(c.roughness_m, "roughness_m")?;
    validate_non_negative(c.clearance_m, "clearance_m")?;
    validate_non_negative(c.distance_m, "distance_m")
}
