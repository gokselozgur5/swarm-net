//! State-based Positive-Negative (PN-Counter) CRDT for distributed swarm accounting.

use std::collections::BTreeMap;
use std::fmt;

/// Error returned when a PN-Counter operation receives invalid input.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum PnCounterError {
    /// Replica identifier cannot be empty or whitespace-only.
    EmptyReplicaId,
}

impl fmt::Display for PnCounterError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::EmptyReplicaId => write!(f, "replica_id cannot be empty"),
        }
    }
}

impl std::error::Error for PnCounterError {}

/// State-based PN-Counter CRDT tracking distributed increments and decrements.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct PnCounterCrdt {
    pub(crate) positive: BTreeMap<String, u64>,
    pub(crate) negative: BTreeMap<String, u64>,
}

impl PnCounterCrdt {
    /// Creates an empty PN-Counter CRDT.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    pub(crate) fn validate_replica_id(replica_id: &str) -> Result<(), PnCounterError> {
        if replica_id.trim().is_empty() {
            return Err(PnCounterError::EmptyReplicaId);
        }
        Ok(())
    }
}
