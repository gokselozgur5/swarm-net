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

pub fn select_best(
    config: &SectorScorerConfig,
    candidates: &[SectorCandidate],
) -> Result<Option<ScoredSector>, String> {
    validate_config(config)?;
    if candidates.is_empty() {
        return Ok(None);
    }
    let mut best: Option<ScoredSector> = None;
    for c in candidates {
        validate_candidate(c)?;
        let score = config.staleness_weight * c.age_s + config.priority_weight * c.priority
            - config.distance_penalty * c.distance_m;
        let is_better = match best {
            None => true,
            Some(prev) => {
                score > prev.score || (score == prev.score && c.sector_id < prev.sector_id)
            }
        };
        if is_better {
            best = Some(ScoredSector {
                sector_id: c.sector_id,
                score,
            });
        }
    }
    Ok(best)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cfg() -> SectorScorerConfig {
        SectorScorerConfig {
            staleness_weight: 2.0,
            priority_weight: 10.0,
            distance_penalty: 0.5,
        }
    }

    #[test]
    fn rejects_invalid_inputs() {
        let bad_cfg = SectorScorerConfig {
            staleness_weight: f64::NAN,
            ..cfg()
        };
        assert!(select_best(&bad_cfg, &[]).is_err());
        let neg_cfg = SectorScorerConfig {
            distance_penalty: -0.1,
            ..cfg()
        };
        assert!(select_best(&neg_cfg, &[]).is_err());
        let bad_c = SectorCandidate {
            sector_id: 1,
            age_s: f64::INFINITY,
            priority: 1.0,
            distance_m: 1.0,
        };
        assert!(select_best(&cfg(), &[bad_c]).is_err());
        let neg_c = SectorCandidate {
            sector_id: 2,
            age_s: 1.0,
            priority: 1.0,
            distance_m: -5.0,
        };
        assert!(select_best(&cfg(), &[neg_c]).is_err());
    }

    #[test]
    fn empty_candidates_returns_none() {
        assert_eq!(select_best(&cfg(), &[]).unwrap(), None);
    }

    #[test]
    fn higher_staleness_priority_beats_closer_low_priority() {
        let near_low = SectorCandidate {
            sector_id: 1,
            age_s: 5.0,
            priority: 1.0,
            distance_m: 10.0,
        };
        let stale_high = SectorCandidate {
            sector_id: 2,
            age_s: 30.0,
            priority: 5.0,
            distance_m: 50.0,
        };
        let best = select_best(&cfg(), &[near_low, stale_high])
            .unwrap()
            .unwrap();
        assert_eq!(best.sector_id, 2);
        assert!((best.score - 85.0).abs() < 1e-12);
    }

    #[test]
    fn tie_breaks_by_smallest_sector_id() {
        let a = SectorCandidate {
            sector_id: 7,
            age_s: 10.0,
            priority: 2.0,
            distance_m: 4.0,
        };
        let b = SectorCandidate {
            sector_id: 3,
            age_s: 10.0,
            priority: 2.0,
            distance_m: 4.0,
        };
        let best = select_best(&cfg(), &[a, b]).unwrap().unwrap();
        assert_eq!(best.sector_id, 3);
    }
}
