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

    /// Builds a compact version digest of all local keys.
    pub fn digest(&self) -> BTreeMap<String, u64> {
        self.entries
            .iter()
            .map(|(k, v)| (k.clone(), v.version))
            .collect()
    }

    /// Returns entries that are newer than the remote digest.
    pub fn diff_for_digest(&self, remote: &BTreeMap<String, u64>) -> Vec<GossipEntry> {
        self.entries
            .iter()
            .filter(|(k, v)| remote.get(*k).map_or(true, |&rv| v.version > rv))
            .map(|(_, v)| v.clone())
            .collect()
    }

    /// Merges incoming entries, keeping higher versions (tie-break by origin_id).
    pub fn merge_entries(&mut self, incoming: &[GossipEntry]) -> usize {
        let mut updated = 0;
        for entry in incoming {
            let replace = match self.entries.get(&entry.key) {
                None => true,
                Some(cur) => {
                    entry.version > cur.version
                        || (entry.version == cur.version && entry.origin_id > cur.origin_id)
                }
            };
            if replace {
                self.entries.insert(entry.key.clone(), entry.clone());
                updated += 1;
            }
        }
        updated
    }
}
