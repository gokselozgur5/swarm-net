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
