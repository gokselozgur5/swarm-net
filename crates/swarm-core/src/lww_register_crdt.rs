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
}
