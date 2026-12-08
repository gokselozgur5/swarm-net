//! Over-The-Air (OTA) firmware update manager for swarm nodes.

use hmac::{Hmac, Mac};
use sha2::{Digest, Sha256};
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
        Self {
            major,
            minor,
            patch,
        }
    }
}

/// Firmware image manifest.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct OtaManifest {
    pub version: OtaVersion,
    pub total_bytes: usize,
    pub chunk_size: usize,
    pub signature: [u8; 32],
    pub chunk_sha256: Vec<[u8; 32]>,
    pub image_sha256: [u8; 32],
}

impl OtaManifest {
    fn mac(&self, key: &[u8]) -> Result<Hmac<Sha256>, OtaError> {
        if key.is_empty() {
            return Err(OtaError::InvalidManifest);
        }
        let mut mac = Hmac::<Sha256>::new_from_slice(key).map_err(|_| OtaError::InvalidManifest)?;
        mac.update(b"swarm-core/ota/v1");
        for field in [self.version.major, self.version.minor, self.version.patch] {
            mac.update(&field.to_be_bytes());
        }
        mac.update(&(self.total_bytes as u64).to_be_bytes());
        mac.update(&(self.chunk_size as u64).to_be_bytes());
        mac.update(&self.image_sha256);
        for digest in &self.chunk_sha256 {
            mac.update(digest);
        }
        Ok(mac)
    }

    pub fn sign(&mut self, key: &[u8]) -> Result<(), OtaError> {
        self.signature = self.mac(key)?.finalize().into_bytes().into();
        Ok(())
    }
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
    ChecksumMismatch,
    IncompleteImage,
    NodeNotFound,
    InvalidTransition { from: OtaStage, to: OtaStage },
}

/// Tracks chunked firmware download and verification for a manifest.
#[derive(Debug, Clone)]
pub struct OtaSession {
    manifest: OtaManifest,
    chunks: BTreeMap<usize, Vec<u8>>,
}

impl OtaSession {
    pub fn new(manifest: OtaManifest, trusted_key: &[u8]) -> Result<Self, OtaError> {
        if manifest.total_bytes == 0 || manifest.chunk_size == 0 {
            return Err(OtaError::InvalidManifest);
        }
        if manifest.chunk_sha256.len() != manifest.total_bytes.div_ceil(manifest.chunk_size) {
            return Err(OtaError::InvalidManifest);
        }
        manifest
            .mac(trusted_key)?
            .verify_slice(&manifest.signature)
            .map_err(|_| OtaError::InvalidManifest)?;
        Ok(Self {
            manifest,
            chunks: BTreeMap::new(),
        })
    }

    pub fn expected_chunks(&self) -> usize {
        self.manifest.total_bytes.div_ceil(self.manifest.chunk_size)
    }

    pub fn receive_chunk(&mut self, index: usize, data: Vec<u8>) -> Result<(), OtaError> {
        if index >= self.expected_chunks() {
            return Err(OtaError::ChunkOutOfRange);
        }
        let remaining = self.manifest.total_bytes - index * self.manifest.chunk_size;
        if data.len() != remaining.min(self.manifest.chunk_size) {
            return Err(OtaError::ChunkOutOfRange);
        }
        if Sha256::digest(&data)[..] != self.manifest.chunk_sha256[index] {
            return Err(OtaError::ChecksumMismatch);
        }
        self.chunks.insert(index, data);
        Ok(())
    }

    pub fn verify_image(&self) -> Result<(), OtaError> {
        if self.chunks.len() != self.expected_chunks() {
            return Err(OtaError::IncompleteImage);
        }
        let mut hash = Sha256::new();
        for chunk in self.chunks.values() {
            hash.update(chunk);
        }
        if hash.finalize()[..] != self.manifest.image_sha256 {
            return Err(OtaError::ChecksumMismatch);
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
        let stage = self
            .stages
            .get_mut(&node_id)
            .ok_or(OtaError::NodeNotFound)?;
        if *stage != OtaStage::Downloading {
            return Err(OtaError::InvalidTransition {
                from: *stage,
                to: OtaStage::Verified,
            });
        }
        *stage = OtaStage::Verified;
        Ok(())
    }

    pub fn apply_node(&mut self, node_id: u32) -> Result<(), OtaError> {
        let stage = self
            .stages
            .get_mut(&node_id)
            .ok_or(OtaError::NodeNotFound)?;
        if *stage != OtaStage::Verified {
            return Err(OtaError::InvalidTransition {
                from: *stage,
                to: OtaStage::Applied,
            });
        }
        *stage = OtaStage::Applied;
        Ok(())
    }

    pub fn rollback_node(&mut self, node_id: u32) -> Result<(), OtaError> {
        let stage = self
            .stages
            .get_mut(&node_id)
            .ok_or(OtaError::NodeNotFound)?;
        if !matches!(
            *stage,
            OtaStage::Downloading | OtaStage::Verified | OtaStage::Applied
        ) {
            return Err(OtaError::InvalidTransition {
                from: *stage,
                to: OtaStage::RolledBack,
            });
        }
        *stage = OtaStage::RolledBack;
        Ok(())
    }

    pub fn node_stage(&self, node_id: u32) -> Option<OtaStage> {
        self.stages.get(&node_id).copied()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn chunk_lengths_follow_the_manifest_even_on_retry() {
        let mut manifest = OtaManifest {
            signature: [0; 32],
            version: OtaVersion::new(1, 0, 0),
            total_bytes: 6,
            chunk_size: 4,
            chunk_sha256: b"sample"
                .chunks(4)
                .map(|c| Sha256::digest(c).into())
                .collect(),
            image_sha256: Sha256::digest(b"sample").into(),
        };
        manifest.sign(b"test key").unwrap();
        assert!(OtaSession::new(manifest.clone(), b"wrong key").is_err());
        let mut altered = manifest.clone();
        altered.version.patch += 1;
        assert!(OtaSession::new(altered, b"test key").is_err());
        let mut session = OtaSession::new(manifest, b"test key").unwrap();
        for (index, size) in [(0, 3), (0, 5), (1, 1), (1, 3)] {
            assert!(session.receive_chunk(index, vec![0; size]).is_err());
        }
        assert!(session.receive_chunk(1, b"xx".to_vec()).is_err());
        session.receive_chunk(1, b"le".to_vec()).unwrap();
        session.receive_chunk(1, b"le".to_vec()).unwrap();
        assert_eq!(session.verify_image(), Err(OtaError::IncompleteImage));
        session.receive_chunk(0, b"samp".to_vec()).unwrap();
        assert!(session.receive_chunk(0, vec![0; 3]).is_err());
        assert_eq!(session.verify_image(), Ok(()));
    }

    #[test]
    fn session_verifies_valid_chunks() {
        let payload = b"firmware-v1".to_vec();
        let mut manifest = OtaManifest {
            signature: [0; 32],
            version: OtaVersion::new(1, 0, 0),
            total_bytes: payload.len(),
            chunk_size: 4,
            chunk_sha256: payload
                .chunks(4)
                .map(|c| Sha256::digest(c).into())
                .collect(),
            image_sha256: Sha256::digest(&payload).into(),
        };
        manifest.sign(b"test key").unwrap();
        let mut session = OtaSession::new(manifest, b"test key").unwrap();
        for (i, chunk) in payload.chunks(4).enumerate() {
            session.receive_chunk(i, chunk.to_vec()).unwrap();
        }
        assert!(session.verify_image().is_ok());
    }

    #[test]
    fn session_rejects_bad_checksum_and_oob() {
        let mut manifest = OtaManifest {
            signature: [0; 32],
            version: OtaVersion::new(1, 0, 1),
            total_bytes: 4,
            chunk_size: 4,
            chunk_sha256: [1u8, 2, 3, 4]
                .chunks(4)
                .map(|c| Sha256::digest(c).into())
                .collect(),
            image_sha256: [0; 32],
        };
        manifest.sign(b"test key").unwrap();
        let mut session = OtaSession::new(manifest, b"test key").unwrap();
        assert_eq!(
            session.receive_chunk(1, vec![1]),
            Err(OtaError::ChunkOutOfRange)
        );
        session.receive_chunk(0, vec![1, 2, 3, 4]).unwrap();
        assert!(matches!(
            session.verify_image(),
            Err(OtaError::ChecksumMismatch)
        ));
    }

    #[test]
    fn rollout_rejects_out_of_order_transitions() {
        let mut manager = OtaManager::new();
        manager.start_rollout(&[1]);
        assert!(manager.apply_node(1).is_err());
        assert_eq!(manager.node_stage(1), Some(OtaStage::Downloading));
        manager.mark_verified(1).unwrap();
        assert!(manager.mark_verified(1).is_err());
        manager.apply_node(1).unwrap();
        assert!(manager.apply_node(1).is_err());
        assert!(manager.mark_verified(1).is_err());
        manager.rollback_node(1).unwrap();
        assert!(manager.apply_node(1).is_err());
        assert!(manager.mark_verified(1).is_err());
        assert!(manager.rollback_node(1).is_err());
        assert_eq!(manager.node_stage(1), Some(OtaStage::RolledBack));
        manager.start_rollout(&[1]);
        manager.mark_verified(1).unwrap();
        manager.rollback_node(1).unwrap();
    }

    #[test]
    fn manager_tracks_rollout_and_rollback() {
        let mut mgr = OtaManager::new();
        mgr.start_rollout(&[1, 2]);
        mgr.mark_verified(1).unwrap();
        mgr.apply_node(1).unwrap();
        mgr.rollback_node(2).unwrap();
        assert_eq!(mgr.node_stage(1), Some(OtaStage::Applied));
        assert_eq!(mgr.node_stage(2), Some(OtaStage::RolledBack));
        assert_eq!(mgr.apply_node(99), Err(OtaError::NodeNotFound));
    }
}
