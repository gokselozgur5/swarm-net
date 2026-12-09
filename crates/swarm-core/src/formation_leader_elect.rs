//! Deterministic weighted formation leader election.

/// Candidate node metrics for leader election.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LeaderCandidate {
    pub node_id: u64,
    pub health: f64,
    pub battery: f64,
    pub link_quality: f64,
}

/// Weights applied to each candidate metric.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ElectionWeights {
    pub health: f64,
    pub battery: f64,
    pub link_quality: f64,
}

impl Default for ElectionWeights {
    fn default() -> Self {
        Self {
            health: 0.4,
            battery: 0.35,
            link_quality: 0.25,
        }
    }
}

/// Result of a formation leader election.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ElectionResult {
    pub leader_id: u64,
    pub score: f64,
}

/// Returns true if all candidate metrics are finite and within [0.0, 1.0].
pub fn is_valid_candidate(c: &LeaderCandidate) -> bool {
    let in_unit = |v: f64| v.is_finite() && (0.0..=1.0).contains(&v);
    in_unit(c.health) && in_unit(c.battery) && in_unit(c.link_quality)
}

/// Computes the weighted election score for a valid candidate.
pub fn score_candidate(c: &LeaderCandidate, w: &ElectionWeights) -> Option<f64> {
    if !is_valid_candidate(c)
        || !w.health.is_finite()
        || !w.battery.is_finite()
        || !w.link_quality.is_finite()
    {
        return None;
    }
    Some(c.health * w.health + c.battery * w.battery + c.link_quality * w.link_quality)
}

/// Elects the formation leader with highest weighted score and lowest node_id tie-break.
pub fn elect_formation_leader(
    candidates: &[LeaderCandidate],
    weights: &ElectionWeights,
) -> Option<ElectionResult> {
    let mut best: Option<ElectionResult> = None;
    for c in candidates {
        let Some(score) = score_candidate(c, weights) else {
            continue;
        };
        let replace = match best {
            None => true,
            Some(cur) => {
                score > cur.score || ((score - cur.score).abs() <= 1e-12 && c.node_id < cur.leader_id)
            }
        };
        if replace {
            best = Some(ElectionResult {
                leader_id: c.node_id,
                score,
            });
        }
    }
    best
}
