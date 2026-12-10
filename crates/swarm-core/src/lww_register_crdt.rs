use std::collections::BTreeMap;
use std::fmt;

/// Error returned by [`LwwRegisterMap`] operations.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum LwwError {
    EmptyKey,
    EmptyNodeId,
}

impl fmt::Display for LwwError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::EmptyKey => write!(f, "key must not be empty"),
            Self::EmptyNodeId => write!(f, "node_id must not be empty"),
        }
    }
}

impl std::error::Error for LwwError {}

/// Single LWW element-map entry with optional tombstone (`None`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct LwwEntry<V> {
    pub value: Option<V>,
    pub timestamp: u64,
    pub node_id: String,
}

/// Partition-tolerant Last-Write-Wins Element-Map CRDT.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct LwwRegisterMap<V> {
    node_id: String,
    entries: BTreeMap<String, LwwEntry<V>>,
}

impl<V> LwwRegisterMap<V> {
    /// Create a new LWW register map bound to `node_id`.
    pub fn new(node_id: impl Into<String>) -> Result<Self, LwwError> {
        let node_id = node_id.into();
        if node_id.trim().is_empty() {
            return Err(LwwError::EmptyNodeId);
        }
        Ok(Self {
            node_id,
            entries: BTreeMap::new(),
        })
    }

    fn validate_key(key: &str) -> Result<(), LwwError> {
        if key.trim().is_empty() {
            return Err(LwwError::EmptyKey);
        }
        Ok(())
    }

    fn apply_entry(&mut self, key: String, incoming: LwwEntry<V>)
    where
        V: Clone,
    {
        let replace = match self.entries.get(&key) {
            None => true,
            Some(cur) => (incoming.timestamp, &incoming.node_id) > (cur.timestamp, &cur.node_id),
        };
        if replace {
            self.entries.insert(key, incoming);
        }
    }

    /// Set `key` to `value` at `timestamp` using this map's `node_id`.
    pub fn set(&mut self, key: impl Into<String>, value: V, timestamp: u64) -> Result<(), LwwError>
    where
        V: Clone,
    {
        let key = key.into();
        Self::validate_key(&key)?;
        let entry = LwwEntry {
            value: Some(value),
            timestamp,
            node_id: self.node_id.clone(),
        };
        self.apply_entry(key, entry);
        Ok(())
    }

    /// Record a tombstone deletion for `key` at `timestamp`.
    pub fn delete(&mut self, key: impl Into<String>, timestamp: u64) -> Result<(), LwwError>
    where
        V: Clone,
    {
        let key = key.into();
        Self::validate_key(&key)?;
        let entry = LwwEntry {
            value: None,
            timestamp,
            node_id: self.node_id.clone(),
        };
        self.apply_entry(key, entry);
        Ok(())
    }

    /// Merge another [`LwwRegisterMap`] into `self` deterministically.
    pub fn merge(&mut self, other: &Self)
    where
        V: Clone,
    {
        for (key, entry) in &other.entries {
            self.apply_entry(key.clone(), entry.clone());
        }
    }

    /// Return the live value for `key`, or `None` if absent or tombstoned.
    pub fn get(&self, key: &str) -> Option<&V> {
        self.entries.get(key).and_then(|e| e.value.as_ref())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn guards_reject_empty_node_id_and_key() {
        assert_eq!(LwwRegisterMap::<i32>::new(" "), Err(LwwError::EmptyNodeId));
        let mut map = LwwRegisterMap::new("n1").unwrap();
        assert_eq!(map.set("", 1, 10), Err(LwwError::EmptyKey));
        assert_eq!(map.delete("  ", 10), Err(LwwError::EmptyKey));
    }

    #[test]
    fn tie_breaking_and_tombstone_delete() {
        let mut a = LwwRegisterMap::new("node-a").unwrap();
        let mut b = LwwRegisterMap::new("node-b").unwrap();
        a.set("k", "from-a", 10).unwrap();
        b.set("k", "from-b", 10).unwrap();
        a.merge(&b);
        assert_eq!(a.get("k"), Some(&"from-b"));
        a.delete("k", 11).unwrap();
        assert_eq!(a.get("k"), None);
    }

    #[test]
    fn merge_is_commutative_associative_and_idempotent() {
        let mut a = LwwRegisterMap::new("n1").unwrap();
        let mut b = LwwRegisterMap::new("n2").unwrap();
        let mut c = LwwRegisterMap::new("n3").unwrap();
        a.set("x", 1, 5).unwrap();
        b.set("x", 2, 5).unwrap();
        c.delete("x", 6).unwrap();
        c.set("y", 9, 4).unwrap();

        let mut ab = a.clone();
        ab.merge(&b);
        let mut ba = b.clone();
        ba.merge(&a);
        assert_eq!(ab.get("x"), ba.get("x"));

        let mut ab_c = ab.clone();
        ab_c.merge(&c);
        let mut bc = b.clone();
        bc.merge(&c);
        let mut a_bc = a.clone();
        a_bc.merge(&bc);
        assert_eq!(ab_c.get("x"), a_bc.get("x"));
        assert_eq!(ab_c.get("y"), a_bc.get("y"));

        let before = ab_c.clone();
        ab_c.merge(&before);
        assert_eq!(ab_c.get("x"), before.get("x"));
        assert_eq!(ab_c.get("y"), before.get("y"));
    }
}
