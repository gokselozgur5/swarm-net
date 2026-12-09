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

pub fn score_candidate(
    c: &LandingZoneCandidate,
    cfg: &LandingScorerConfig,
) -> Result<LandingScore, LandingScorerError> {
    validate_config(cfg)?;
    validate_candidate(c)?;

    let feasible = c.slope_deg <= cfg.max_slope_deg
        && c.roughness_m <= cfg.max_roughness_m
        && c.clearance_m >= cfg.min_clearance_m;

    let slope_score = (1.0 - c.slope_deg / cfg.max_slope_deg).clamp(0.0, 1.0);
    let rough_score = (1.0 - c.roughness_m / cfg.max_roughness_m).clamp(0.0, 1.0);
    let clear_denom = (cfg.min_clearance_m * 2.0).max(1.0);
    let clear_score = (c.clearance_m / clear_denom).clamp(0.0, 1.0);
    let dist_score = (1.0 - c.distance_m / cfg.max_distance_m).clamp(0.0, 1.0);

    let weight_sum =
        cfg.slope_weight + cfg.roughness_weight + cfg.clearance_weight + cfg.distance_weight;
    let raw = cfg.slope_weight * slope_score
        + cfg.roughness_weight * rough_score
        + cfg.clearance_weight * clear_score
        + cfg.distance_weight * dist_score;
    let score = if feasible { raw / weight_sum } else { 0.0 };

    Ok(LandingScore {
        id: c.id,
        score,
        feasible,
    })
}

pub fn select_best_zone(
    candidates: &[LandingZoneCandidate],
    cfg: &LandingScorerConfig,
) -> Result<Option<LandingScore>, LandingScorerError> {
    if candidates.is_empty() {
        return Err(LandingScorerError::EmptyCandidates);
    }
    let mut best: Option<LandingScore> = None;
    for c in candidates {
        let s = score_candidate(c, cfg)?;
        if s.feasible && best.map_or(true, |b| s.score > b.score) {
            best = Some(s);
        }
    }
    Ok(best)
}
