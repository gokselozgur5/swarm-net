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
