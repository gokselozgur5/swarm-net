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

    /// Compute pull (missing/stale locally) and push (newer/extra locally) key sets.
    pub fn compute_delta(&self, remote: &Self) -> DigestDelta {
        let mut pull_keys = Vec::new();
        let mut push_keys = Vec::new();
        for (key, &local_ver) in &self.entries {
            match remote.entries.get(key) {
                Some(&remote_ver) if local_ver < remote_ver => pull_keys.push(key.clone()),
                Some(&remote_ver) if local_ver > remote_ver => push_keys.push(key.clone()),
                None => push_keys.push(key.clone()),
                _ => {}
            }
        }
        for key in remote.entries.keys() {
            if !self.entries.contains_key(key) {
                pull_keys.push(key.clone());
            }
        }
        pull_keys.sort();
        push_keys.sort();
        DigestDelta {
            pull_keys,
            push_keys,
        }
    }

    /// Merge remote entries into local digest, keeping the maximum version per key.
    pub fn merge_remote(&mut self, remote: &Self) {
        for (key, &remote_ver) in &remote.entries {
            self.entries
                .entry(key.clone())
                .and_modify(|v| *v = (*v).max(remote_ver))
                .or_insert(remote_ver);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn entry(key: &str, version: u64) -> DigestEntry {
        DigestEntry {
            key: key.to_string(),
            version,
        }
    }

    #[test]
    fn rejects_empty_and_duplicate_keys() {
        assert_eq!(
            GossipDigest::from_entries(&[entry("  ", 1)]),
            Err(DigestError::EmptyKey)
        );
        assert_eq!(
            GossipDigest::from_entries(&[entry("k1", 1), entry("k1", 2)]),
            Err(DigestError::DuplicateKey("k1".to_string()))
        );
    }

    #[test]
    fn computes_pull_and_push_deltas_and_merges() {
        let mut local = GossipDigest::from_entries(&[
            entry("a", 2),
            entry("b", 1),
            entry("c", 5),
        ])
        .unwrap();
        let remote = GossipDigest::from_entries(&[
            entry("a", 2),
            entry("b", 4),
            entry("d", 3),
        ])
        .unwrap();

        let delta = local.compute_delta(&remote);
        assert_eq!(delta.pull_keys, vec!["b", "d"]);
        assert_eq!(delta.push_keys, vec!["c"]);

        local.merge_remote(&remote);
        assert_eq!(local.entries.get("b"), Some(&4));
        assert_eq!(local.entries.get("c"), Some(&5));
        assert_eq!(local.entries.get("d"), Some(&3));
    }
}
