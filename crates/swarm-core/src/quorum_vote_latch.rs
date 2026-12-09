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
}
