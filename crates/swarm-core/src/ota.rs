//! Over-The-Air (OTA) firmware update manager for swarm nodes.

use std::collections::BTreeMap;

/// Semantic version for OTA firmware images.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub struct OtaVersion {
    pub major: u16,
    pub minor: u16,
    pub patch: u16,
}

impl OtaVersion {
    pub const fn new(major: u16, minor: u16, patch: u16) -> Self {
        Self { major, minor, patch }
    }
}

/// Firmware image manifest.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct OtaManifest {
    pub version: OtaVersion,
    pub total_bytes: usize,
    pub chunk_size: usize,
    pub checksum: u32,
}

/// Rollout stage for a single node.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OtaStage {
    Idle,
    Downloading,
    Verified,
    Applied,
    RolledBack,
}

/// Errors returned by OTA operations.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum OtaError {
    InvalidManifest,
    ChunkOutOfRange,
    ChecksumMismatch { expected: u32, actual: u32 },
    IncompleteImage,
    NodeNotFound,
}
