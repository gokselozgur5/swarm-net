#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SectorScorerConfig {
    pub staleness_weight: f64,
    pub priority_weight: f64,
    pub distance_penalty: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SectorCandidate {
    pub sector_id: u32,
    pub age_s: f64,
    pub priority: f64,
    pub distance_m: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ScoredSector {
    pub sector_id: u32,
    pub score: f64,
}

fn validate_non_neg(value: f64, name: &str) -> Result<(), String> {
    if !value.is_finite() || value < 0.0 {
        return Err(format!("{name} must be finite and >= 0.0, got {value}"));
    }
    Ok(())
}

pub(crate) fn validate_config(cfg: &SectorScorerConfig) -> Result<(), String> {
    validate_non_neg(cfg.staleness_weight, "staleness_weight")?;
    validate_non_neg(cfg.priority_weight, "priority_weight")?;
    validate_non_neg(cfg.distance_penalty, "distance_penalty")
}

pub(crate) fn validate_candidate(c: &SectorCandidate) -> Result<(), String> {
    validate_non_neg(c.age_s, "age_s")?;
    validate_non_neg(c.priority, "priority")?;
    validate_non_neg(c.distance_m, "distance_m")
}
