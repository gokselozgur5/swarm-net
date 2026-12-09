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
