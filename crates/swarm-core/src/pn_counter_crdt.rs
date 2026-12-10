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

    /// Increments the counter for the given replica by `delta`.
    pub fn increment(&mut self, replica_id: &str, delta: u64) -> Result<(), PnCounterError> {
        Self::validate_replica_id(replica_id)?;
        let entry = self.positive.entry(replica_id.to_string()).or_insert(0);
        *entry = entry.saturating_add(delta);
        Ok(())
    }

    /// Decrements the counter for the given replica by `delta`.
    pub fn decrement(&mut self, replica_id: &str, delta: u64) -> Result<(), PnCounterError> {
        Self::validate_replica_id(replica_id)?;
        let entry = self.negative.entry(replica_id.to_string()).or_insert(0);
        *entry = entry.saturating_add(delta);
        Ok(())
    }

    /// Returns the net counter value (sum of increments minus sum of decrements).
    #[must_use]
    pub fn value(&self) -> i128 {
        let pos: i128 = self.positive.values().map(|&v| i128::from(v)).sum();
        let neg: i128 = self.negative.values().map(|&v| i128::from(v)).sum();
        pos - neg
    }

    /// Merges another PN-Counter state into `self` via elementwise max.
    pub fn merge(&mut self, other: &Self) {
        Self::merge_map(&mut self.positive, &other.positive);
        Self::merge_map(&mut self.negative, &other.negative);
    }

    fn merge_map(target: &mut BTreeMap<String, u64>, source: &BTreeMap<String, u64>) {
        for (replica, &count) in source {
            let entry = target.entry(replica.clone()).or_insert(0);
            *entry = (*entry).max(count);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_empty_replica_id() {
        let mut counter = PnCounterCrdt::new();
        assert_eq!(
            counter.increment("", 1),
            Err(PnCounterError::EmptyReplicaId)
        );
        assert_eq!(
            counter.decrement("  ", 1),
            Err(PnCounterError::EmptyReplicaId)
        );
    }

    #[test]
    fn tracks_increments_decrements_and_negative_net_value() {
        let mut counter = PnCounterCrdt::new();
        counter.increment("uav-1", 10).unwrap();
        counter.decrement("uav-1", 4).unwrap();
        counter.decrement("uav-2", 9).unwrap();
        assert_eq!(counter.value(), -3);
    }

    #[test]
    fn merge_is_commutative_associative_and_idempotent() {
        let mut a = PnCounterCrdt::new();
        a.increment("r1", 5).unwrap();
        a.decrement("r1", 2).unwrap();
        let mut b = PnCounterCrdt::new();
        b.increment("r2", 8).unwrap();
        b.decrement("r1", 4).unwrap();
        let mut c = PnCounterCrdt::new();
        c.increment("r1", 7).unwrap();

        let mut ab = a.clone();
        ab.merge(&b);
        let mut ba = b.clone();
        ba.merge(&a);
        assert_eq!(ab, ba);
        let mut ab_c = ab.clone();
        ab_c.merge(&c);
        let mut bc = b.clone();
        bc.merge(&c);
        let mut a_bc = a.clone();
        a_bc.merge(&bc);
        assert_eq!(ab_c, a_bc);
        let before = ab_c.clone();
        ab_c.merge(&before);
        assert_eq!(ab_c, before);
        assert_eq!(ab_c.value(), 11);
    }
}
