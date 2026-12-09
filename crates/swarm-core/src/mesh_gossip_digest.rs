//! Anti-entropy version-vector gossip digest comparator and delta generator.

use std::collections::{BTreeMap, BTreeSet};

/// A single key-version pair in a gossip digest.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DigestEntry {
    pub key: String,
    pub version: u64,
}

/// Errors returned when constructing or comparing gossip digests.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum DigestError {
    EmptyKey,
    DuplicateKey(String),
}

/// Delta computed between a local digest and a remote digest.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct DigestDelta {
    /// Keys missing locally or older than the remote version.
    pub pull_keys: Vec<String>,
    /// Keys missing remotely or newer locally than the remote version.
    pub push_keys: Vec<String>,
}

/// Validated map of state keys to monotonic version numbers.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct GossipDigest {
    pub entries: BTreeMap<String, u64>,
}

impl GossipDigest {
    /// Build a validated digest from a slice of entries.
    pub fn from_entries(entries: &[DigestEntry]) -> Result<Self, DigestError> {
        let mut map = BTreeMap::new();
        let mut seen = BTreeSet::new();
        for entry in entries {
            if entry.key.trim().is_empty() {
                return Err(DigestError::EmptyKey);
            }
            if !seen.insert(entry.key.as_str()) {
                return Err(DigestError::DuplicateKey(entry.key.clone()));
            }
            map.insert(entry.key.clone(), entry.version);
        }
        Ok(Self { entries: map })
    }
}
