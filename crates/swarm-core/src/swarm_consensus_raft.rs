//! Lightweight swarm leader election and term lease with split-brain guard.

use std::collections::{BTreeMap, BTreeSet};

/// Errors returned by Raft election and lease operations.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RaftError {
    InvalidConfig,
    InvalidInput,
    NotLeader,
    StaleTerm,
}

/// Consensus role of a node within the current Raft term.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RaftRole {
    Follower,
    Candidate,
    Leader,
}

/// Timing and quorum configuration for swarm Raft consensus.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RaftConfig {
    pub cluster_size: usize,
    pub election_timeout_s: f64,
    pub heartbeat_interval_s: f64,
    pub lease_duration_s: f64,
}

impl Default for RaftConfig {
    fn default() -> Self {
        Self {
            cluster_size: 3,
            election_timeout_s: 1.5,
            heartbeat_interval_s: 0.3,
            lease_duration_s: 1.2,
        }
    }
}

impl RaftConfig {
    /// Validates cluster size, finite positive timings, and lease ordering.
    pub fn validate(&self) -> Result<(), RaftError> {
        let valid_times = [self.election_timeout_s, self.heartbeat_interval_s, self.lease_duration_s]
            .iter()
            .all(|v| v.is_finite() && *v > 0.0);
        if self.cluster_size == 0
            || !valid_times
            || self.heartbeat_interval_s >= self.lease_duration_s
            || self.lease_duration_s > self.election_timeout_s
        {
            return Err(RaftError::InvalidConfig);
        }
        Ok(())
    }

    /// Returns the strict majority quorum required for leader election and lease renewal.
    pub fn quorum_size(&self) -> usize {
        self.cluster_size / 2 + 1
    }
}

/// Computes the strict majority quorum size for a cluster of `cluster_size` nodes.
pub fn quorum_threshold(cluster_size: usize) -> Result<usize, RaftError> {
    if cluster_size == 0 {
        return Err(RaftError::InvalidConfig);
    }
    Ok(cluster_size / 2 + 1)
}

/// Checks whether a candidate log is at least as up-to-date as the local log.
pub fn is_log_up_to_date(cand_term: u64, cand_idx: u64, local_term: u64, local_idx: u64) -> bool {
    cand_term > local_term || (cand_term == local_term && cand_idx >= local_idx)
}
