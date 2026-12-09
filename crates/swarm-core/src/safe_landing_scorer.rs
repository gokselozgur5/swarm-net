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
    let total =
        cfg.slope_weight + cfg.roughness_weight + cfg.clearance_weight + cfg.distance_weight;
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

#[cfg(test)]
mod tests {
    use super::*;

    fn zone(id: u64, slope: f64, rough: f64, clear: f64, dist: f64) -> LandingZoneCandidate {
        LandingZoneCandidate {
            id,
            slope_deg: slope,
            roughness_m: rough,
            clearance_m: clear,
            distance_m: dist,
        }
    }

    #[test]
    fn test_score_feasible_and_infeasible() {
        let cfg = LandingScorerConfig::default();
        let good = score_candidate(&zone(1, 0.0, 0.0, 4.0, 0.0), &cfg).unwrap();
        assert!(good.feasible);
        assert!((good.score - 1.0).abs() < 1e-9);

        let steep = score_candidate(&zone(2, 20.0, 0.0, 4.0, 0.0), &cfg).unwrap();
        assert!(!steep.feasible);
        assert_eq!(steep.score, 0.0);
    }

    #[test]
    fn test_select_best_zone() {
        let cfg = LandingScorerConfig::default();
        let list = [
            zone(1, 10.0, 0.2, 2.5, 200.0),
            zone(2, 2.0, 0.05, 4.0, 50.0),
            zone(3, 25.0, 0.0, 5.0, 10.0),
        ];
        let best = select_best_zone(&list, &cfg).unwrap().unwrap();
        assert_eq!(best.id, 2);
    }

    #[test]
    fn test_invalid_inputs_and_empty() {
        let cfg = LandingScorerConfig::default();
        assert!(score_candidate(&zone(1, f64::NAN, 0.1, 3.0, 10.0), &cfg).is_err());
        assert!(score_candidate(&zone(1, 1.0, f64::INFINITY, 3.0, 10.0), &cfg).is_err());
        assert!(score_candidate(&zone(1, -1.0, 0.1, 3.0, 10.0), &cfg).is_err());
        assert_eq!(
            select_best_zone(&[], &cfg),
            Err(LandingScorerError::EmptyCandidates)
        );
    }
}
