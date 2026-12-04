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

/// Tracks chunked firmware download and verification for a manifest.
#[derive(Debug, Clone)]
pub struct OtaSession {
    manifest: OtaManifest,
    chunks: BTreeMap<usize, Vec<u8>>,
    received_bytes: usize,
}

impl OtaSession {
    pub fn new(manifest: OtaManifest) -> Result<Self, OtaError> {
        if manifest.total_bytes == 0 || manifest.chunk_size == 0 {
            return Err(OtaError::InvalidManifest);
        }
        Ok(Self {
            manifest,
            chunks: BTreeMap::new(),
            received_bytes: 0,
        })
    }

    pub fn expected_chunks(&self) -> usize {
        self.manifest.total_bytes.div_ceil(self.manifest.chunk_size)
    }

    pub fn receive_chunk(&mut self, index: usize, data: Vec<u8>) -> Result<(), OtaError> {
        if index >= self.expected_chunks() || data.is_empty() {
            return Err(OtaError::ChunkOutOfRange);
        }
        if let Some(prev) = self.chunks.insert(index, data) {
            self.received_bytes -= prev.len();
        }
        self.received_bytes += self.chunks[&index].len();
        Ok(())
    }

    pub fn verify_image(&self) -> Result<(), OtaError> {
        if self.received_bytes != self.manifest.total_bytes {
            return Err(OtaError::IncompleteImage);
        }
        let mut hash: u32 = 0x811c_9dc5;
        for chunk in self.chunks.values() {
            for &b in chunk {
                hash ^= b as u32;
                hash = hash.wrapping_mul(0x0100_0193);
            }
        }
        if hash != self.manifest.checksum {
            return Err(OtaError::ChecksumMismatch {
                expected: self.manifest.checksum,
                actual: hash,
            });
        }
        Ok(())
    }
}

/// Manages staged OTA rollout and rollback across swarm nodes.
#[derive(Debug, Default)]
pub struct OtaManager {
    stages: BTreeMap<u32, OtaStage>,
}

impl OtaManager {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn start_rollout(&mut self, node_ids: &[u32]) {
        for &id in node_ids {
            self.stages.insert(id, OtaStage::Downloading);
        }
    }

    pub fn mark_verified(&mut self, node_id: u32) -> Result<(), OtaError> {
        let stage = self.stages.get_mut(&node_id).ok_or(OtaError::NodeNotFound)?;
        *stage = OtaStage::Verified;
        Ok(())
    }

    pub fn apply_node(&mut self, node_id: u32) -> Result<(), OtaError> {
        let stage = self.stages.get_mut(&node_id).ok_or(OtaError::NodeNotFound)?;
        *stage = OtaStage::Applied;
        Ok(())
    }

    pub fn rollback_node(&mut self, node_id: u32) -> Result<(), OtaError> {
        let stage = self.stages.get_mut(&node_id).ok_or(OtaError::NodeNotFound)?;
        *stage = OtaStage::RolledBack;
        Ok(())
    }

    pub fn node_stage(&self, node_id: u32) -> Option<OtaStage> {
        self.stages.get(&node_id).copied()
    }
}
