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

impl GossipEntry {
    fn order_key(&self) -> (u64, u32) {
        (self.version, self.origin_id)
    }
}

/// Errors returned by local gossip writes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GossipError {
    VersionExhausted,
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
    pub fn upsert(
        &mut self,
        key: impl Into<String>,
        value: impl Into<String>,
    ) -> Result<u64, GossipError> {
        let key = key.into();
        let previous = self.entries.get(&key).map_or(0, |e| e.version);
        let next_version = previous
            .checked_add(1)
            .ok_or(GossipError::VersionExhausted)?;
        let entry = GossipEntry {
            key: key.clone(),
            value: value.into(),
            version: next_version,
            origin_id: self.node_id,
        };
        self.entries.insert(key, entry);
        Ok(next_version)
    }

    /// Returns the entry for a key if present.
    pub fn get(&self, key: &str) -> Option<&GossipEntry> {
        self.entries.get(key)
    }

    /// Maps each key to its (version, origin ID) pair.
    pub fn digest(&self) -> BTreeMap<String, (u64, u32)> {
        self.entries
            .iter()
            .map(|(k, v)| (k.clone(), v.order_key()))
            .collect()
    }

    /// Returns entries that are newer than the remote digest.
    pub fn diff_for_digest(&self, remote: &BTreeMap<String, (u64, u32)>) -> Vec<GossipEntry> {
        self.entries
            .iter()
            .filter(|(k, v)| {
                remote
                    .get(*k)
                    .map_or(true, |&remote_key| v.order_key() > remote_key)
            })
            .map(|(_, v)| v.clone())
            .collect()
    }

    /// Merges incoming entries, keeping higher versions (tie-break by origin_id).
    pub fn merge_entries(&mut self, incoming: &[GossipEntry]) -> usize {
        let mut updated = 0;
        for entry in incoming {
            let replace = match self.entries.get(&entry.key) {
                None => true,
                Some(cur) => entry.order_key() > cur.order_key(),
            };
            if replace {
                self.entries.insert(entry.key.clone(), entry.clone());
                updated += 1;
            }
        }
        updated
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn exhausted_version_preserves_the_last_entry() {
        let mut node = GossipNode::new(1);
        let entry = GossipEntry {
            key: "k".into(),
            value: "original".into(),
            version: u64::MAX,
            origin_id: 9,
        };
        node.merge_entries(std::slice::from_ref(&entry));
        assert_eq!(
            node.upsert("k", "replacement"),
            Err(GossipError::VersionExhausted)
        );
        assert_eq!(node.get("k"), Some(&entry));
    }

    #[test]
    fn upsert_bumps_version_and_get_returns_entry() {
        let mut node = GossipNode::new(1);
        assert_eq!(node.upsert("leader", "uav-1"), Ok(1));
        assert_eq!(node.upsert("leader", "uav-2"), Ok(2));
        let entry = node.get("leader").unwrap();
        assert_eq!(entry.value, "uav-2");
        assert_eq!(entry.version, 2);
        assert_eq!(entry.origin_id, 1);
    }

    #[test]
    fn anti_entropy_sync_converges_nodes() {
        let mut a = GossipNode::new(1);
        let mut b = GossipNode::new(2);
        a.upsert("mode", "patrol").unwrap();
        b.upsert("battery", "85").unwrap();

        let diff_a_to_b = a.diff_for_digest(&b.digest());
        assert_eq!(b.merge_entries(&diff_a_to_b), 1);
        assert_eq!(b.get("mode").unwrap().value, "patrol");

        let diff_b_to_a = b.diff_for_digest(&a.digest());
        assert_eq!(a.merge_entries(&diff_b_to_a), 1);
        assert_eq!(a.get("battery").unwrap().value, "85");
    }

    #[test]
    fn merge_tie_breaks_by_higher_origin_id() {
        let mut a = GossipNode::new(1);
        let mut b = GossipNode::new(5);
        a.upsert("k", "from-1").unwrap();
        b.upsert("k", "from-5").unwrap();

        assert!(a.diff_for_digest(&b.digest()).is_empty());
        let incoming = b.diff_for_digest(&a.digest());
        assert_eq!(a.merge_entries(&incoming), 1);
        assert_eq!(a.get("k").unwrap().value, "from-5");
        assert_eq!(a.get("k"), b.get("k"));
        assert!(b.diff_for_digest(&a.digest()).is_empty());
    }
}
