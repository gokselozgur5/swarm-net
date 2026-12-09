use std::collections::BTreeMap;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct QuorumConfig {
    pub quorum_ratio: f64,
    pub total_weight: f64,
    pub expiry_window_s: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum QuorumError {
    InvalidThreshold,
    InvalidTotalWeight,
    InvalidExpiryWindow,
    InvalidVoteWeight,
    InvalidTimestamp,
    EmptyVoterId,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Vote {
    pub voter_id: String,
    pub choice: bool,
    pub weight: f64,
    pub timestamp_s: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct QuorumStatus {
    pub latched: Option<bool>,
    pub yes_weight: f64,
    pub no_weight: f64,
    pub active_voters: usize,
}

#[derive(Debug, Clone)]
pub struct QuorumVoteLatch {
    config: QuorumConfig,
    votes: BTreeMap<String, Vote>,
    latched: Option<bool>,
}

impl QuorumVoteLatch {
    pub fn new(config: QuorumConfig) -> Result<Self, QuorumError> {
        if !config.quorum_ratio.is_finite()
            || config.quorum_ratio <= 0.5
            || config.quorum_ratio > 1.0
        {
            return Err(QuorumError::InvalidThreshold);
        }
        if !config.total_weight.is_finite() || config.total_weight <= 0.0 {
            return Err(QuorumError::InvalidTotalWeight);
        }
        if !config.expiry_window_s.is_finite() || config.expiry_window_s <= 0.0 {
            return Err(QuorumError::InvalidExpiryWindow);
        }
        Ok(Self {
            config,
            votes: BTreeMap::new(),
            latched: None,
        })
    }

    pub fn cast_vote(&mut self, vote: Vote) -> Result<QuorumStatus, QuorumError> {
        if vote.voter_id.trim().is_empty() {
            return Err(QuorumError::EmptyVoterId);
        }
        if !vote.weight.is_finite() || vote.weight <= 0.0 {
            return Err(QuorumError::InvalidVoteWeight);
        }
        if !vote.timestamp_s.is_finite() || vote.timestamp_s < 0.0 {
            return Err(QuorumError::InvalidTimestamp);
        }
        if self.latched.is_some() {
            return Ok(self.status());
        }
        let cutoff = vote.timestamp_s - self.config.expiry_window_s;
        self.votes.retain(|_, v| v.timestamp_s >= cutoff);
        match self.votes.get(&vote.voter_id) {
            Some(existing) if existing.timestamp_s > vote.timestamp_s => {}
            _ => {
                self.votes.insert(vote.voter_id.clone(), vote);
            }
        }
        let status = self.status();
        let threshold = self.config.quorum_ratio * self.config.total_weight;
        if status.yes_weight >= threshold {
            self.latched = Some(true);
        } else if status.no_weight >= threshold {
            self.latched = Some(false);
        }
        Ok(self.status())
    }

    pub fn status(&self) -> QuorumStatus {
        let mut yes_weight = 0.0;
        let mut no_weight = 0.0;
        for vote in self.votes.values() {
            if vote.choice {
                yes_weight += vote.weight;
            } else {
                no_weight += vote.weight;
            }
        }
        QuorumStatus {
            latched: self.latched,
            yes_weight,
            no_weight,
            active_voters: self.votes.len(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cfg() -> QuorumConfig {
        QuorumConfig {
            quorum_ratio: 0.67,
            total_weight: 10.0,
            expiry_window_s: 5.0,
        }
    }

    fn v(id: &str, choice: bool, weight: f64, ts: f64) -> Vote {
        Vote {
            voter_id: id.to_string(),
            choice,
            weight,
            timestamp_s: ts,
        }
    }

    #[test]
    fn rejects_invalid_config_and_votes() {
        assert_eq!(
            QuorumVoteLatch::new(QuorumConfig {
                quorum_ratio: f64::NAN,
                ..cfg()
            })
            .unwrap_err(),
            QuorumError::InvalidThreshold
        );
        assert_eq!(
            QuorumVoteLatch::new(QuorumConfig {
                quorum_ratio: 0.5,
                ..cfg()
            })
            .unwrap_err(),
            QuorumError::InvalidThreshold
        );
        assert_eq!(
            QuorumVoteLatch::new(QuorumConfig {
                total_weight: 0.0,
                ..cfg()
            })
            .unwrap_err(),
            QuorumError::InvalidTotalWeight
        );
        assert_eq!(
            QuorumVoteLatch::new(QuorumConfig {
                expiry_window_s: f64::INFINITY,
                ..cfg()
            })
            .unwrap_err(),
            QuorumError::InvalidExpiryWindow
        );
        let mut q = QuorumVoteLatch::new(cfg()).unwrap();
        assert_eq!(
            q.cast_vote(v("", true, 1.0, 1.0)).unwrap_err(),
            QuorumError::EmptyVoterId
        );
        assert_eq!(
            q.cast_vote(v("a", true, 0.0, 1.0)).unwrap_err(),
            QuorumError::InvalidVoteWeight
        );
        assert_eq!(
            q.cast_vote(v("a", true, 1.0, -1.0)).unwrap_err(),
            QuorumError::InvalidTimestamp
        );
    }

    #[test]
    fn deduplicates_prunes_and_latches() {
        let mut q = QuorumVoteLatch::new(cfg()).unwrap();
        let s1 = q.cast_vote(v("n1", true, 4.0, 1.0)).unwrap();
        assert_eq!(s1.yes_weight, 4.0);
        let s2 = q.cast_vote(v("n1", false, 4.0, 2.0)).unwrap();
        assert_eq!(
            (s2.yes_weight, s2.no_weight, s2.active_voters),
            (0.0, 4.0, 1)
        );
        let s3 = q.cast_vote(v("n2", true, 4.0, 8.0)).unwrap();
        assert_eq!((s3.yes_weight, s3.no_weight, s3.latched), (4.0, 0.0, None));
        let s4 = q.cast_vote(v("n3", true, 3.0, 9.0)).unwrap();
        assert_eq!(s4.latched, Some(true));
        let s5 = q.cast_vote(v("n4", false, 10.0, 10.0)).unwrap();
        assert_eq!(s5.latched, Some(true));
    }
}
