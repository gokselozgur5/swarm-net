//! Epidemic gossip protocol primitives for decentralized swarm state sync.

use std::collections::BTreeMap;

/// A versioned key-value entry propagated via gossip.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct GossipEntry {
    pub key: String,
    pub value: String,
    pub version: u64,
    pub origin_id: u32,
}

/// Decentralized gossip node maintaining versioned state.
#[derive(Debug, Clone)]
pub struct GossipNode {
    pub node_id: u32,
    entries: BTreeMap<String, GossipEntry>,
}

impl GossipNode {
    /// Creates a new gossip node with the given identifier.
    pub fn new(node_id: u32) -> Self {
        Self {
            node_id,
            entries: BTreeMap::new(),
        }
    }

    /// Inserts or updates a local key-value pair, bumping its version.
    pub fn upsert(&mut self, key: impl Into<String>, value: impl Into<String>) -> u64 {
        let key = key.into();
        let next_version = self.entries.get(&key).map_or(1, |e| e.version + 1);
        let entry = GossipEntry {
            key: key.clone(),
            value: value.into(),
            version: next_version,
            origin_id: self.node_id,
        };
        self.entries.insert(key, entry);
        next_version
    }

    /// Returns the entry for a key if present.
    pub fn get(&self, key: &str) -> Option<&GossipEntry> {
        self.entries.get(key)
    }
}
