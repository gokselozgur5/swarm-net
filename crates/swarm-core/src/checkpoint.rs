//! Deterministic state checkpointing and rollback for swarm-net.

use std::fmt;

/// Errors returned by checkpoint operations.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum CheckpointError {
    EmptyId,
    DuplicateId(String),
    NotFound(String),
    CorruptChecksum { expected: u64, actual: u64 },
    InvalidCapacity,
}

impl fmt::Display for CheckpointError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::EmptyId => write!(f, "checkpoint id must not be empty"),
            Self::DuplicateId(id) => write!(f, "duplicate checkpoint id: {id}"),
            Self::NotFound(id) => write!(f, "checkpoint not found: {id}"),
            Self::CorruptChecksum { expected, actual } => {
                write!(f, "checksum mismatch: expected {expected:#x}, got {actual:#x}")
            }
            Self::InvalidCapacity => write!(f, "capacity must be greater than zero"),
        }
    }
}

impl std::error::Error for CheckpointError {}

/// A single checksummed state snapshot.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Checkpoint {
    pub id: String,
    pub seq: u64,
    pub timestamp_ms: u64,
    pub checksum: u64,
    pub payload: Vec<u8>,
}

/// Computes a deterministic 64-bit FNV-1a checksum over `data`.
pub fn fnv1a_64(data: &[u8]) -> u64 {
    let mut hash: u64 = 0xcbf2_9ce4_8422_2325;
    for &byte in data {
        hash ^= u64::from(byte);
        hash = hash.wrapping_mul(0x0100_0000_01b3);
    }
    hash
}

/// Bounded, ordered store of checksummed state checkpoints.
#[derive(Debug, Clone)]
pub struct CheckpointStore {
    max_entries: usize,
    next_seq: u64,
    entries: Vec<Checkpoint>,
}

impl CheckpointStore {
    pub fn new(max_entries: usize) -> Result<Self, CheckpointError> {
        if max_entries == 0 {
            return Err(CheckpointError::InvalidCapacity);
        }
        Ok(Self { max_entries, next_seq: 1, entries: Vec::with_capacity(max_entries) })
    }

    pub fn save(&mut self, id: impl Into<String>, timestamp_ms: u64, payload: Vec<u8>) -> Result<u64, CheckpointError> {
        let id = id.into();
        if id.is_empty() {
            return Err(CheckpointError::EmptyId);
        }
        if self.entries.iter().any(|c| c.id == id) {
            return Err(CheckpointError::DuplicateId(id));
        }
        if self.entries.len() == self.max_entries {
            self.entries.remove(0);
        }
        let seq = self.next_seq;
        self.next_seq += 1;
        let checksum = fnv1a_64(&payload);
        self.entries.push(Checkpoint { id, seq, timestamp_ms, checksum, payload });
        Ok(seq)
    }

    pub fn restore(&self, id: &str) -> Result<&[u8], CheckpointError> {
        let cp = self.entries.iter().find(|c| c.id == id).ok_or_else(|| CheckpointError::NotFound(id.to_string()))?;
        let actual = fnv1a_64(&cp.payload);
        if actual != cp.checksum {
            return Err(CheckpointError::CorruptChecksum { expected: cp.checksum, actual });
        }
        Ok(&cp.payload)
    }

    pub fn rollback_to(&mut self, id: &str) -> Result<usize, CheckpointError> {
        let idx = self.entries.iter().position(|c| c.id == id).ok_or_else(|| CheckpointError::NotFound(id.to_string()))?;
        let removed = self.entries.len() - (idx + 1);
        self.entries.truncate(idx + 1);
        Ok(removed)
    }

    pub fn latest(&self) -> Option<&Checkpoint> { self.entries.last() }
    pub fn len(&self) -> usize { self.entries.len() }
    pub fn is_empty(&self) -> bool { self.entries.is_empty() }
}
