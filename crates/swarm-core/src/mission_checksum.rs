//! Deterministic mission plan Merkle tree and tamper-proof verifier.

use std::fmt;

/// A 256-bit SHA-256 cryptographic digest.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Digest256(pub [u8; 32]);

impl Digest256 {
    /// Returns the lowercase hexadecimal representation of the digest.
    pub fn to_hex(&self) -> String {
        let mut out = String::with_capacity(64);
        for byte in self.0 {
            use std::fmt::Write as _;
            let _ = write!(out, "{byte:02x}");
        }
        out
    }
}

impl fmt::Display for Digest256 {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.to_hex())
    }
}

/// Errors returned during mission checksum construction or verification.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum MissionChecksumError {
    /// Mission plan contains no steps or leaves.
    EmptyMission,
    /// Requested leaf index exceeds tree leaf count.
    IndexOutOfBounds { index: usize, len: usize },
    /// Inclusion proof root does not match expected Merkle root.
    ProofRootMismatch { expected: Digest256, actual: Digest256 },
    /// Step digest does not match the proof leaf digest.
    ProofLeafMismatch,
    /// Mission step contains non-finite floating-point parameters.
    InvalidStepData(String),
}

impl fmt::Display for MissionChecksumError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::EmptyMission => write!(f, "mission contains no steps"),
            Self::IndexOutOfBounds { index, len } => {
                write!(f, "leaf index {index} out of bounds for {len} leaves")
            }
            Self::ProofRootMismatch { expected, actual } => {
                write!(f, "merkle root mismatch: expected {expected}, got {actual}")
            }
            Self::ProofLeafMismatch => write!(f, "step digest does not match proof leaf"),
            Self::InvalidStepData(msg) => write!(f, "invalid mission step data: {msg}"),
        }
    }
}

impl std::error::Error for MissionChecksumError {}

/// Position of a sibling digest when hashing along a Merkle branch.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HashSide {
    /// Sibling sits on the left: `hash(sibling || current)`.
    Left,
    /// Sibling sits on the right: `hash(current || sibling)`.
    Right,
}

/// One sibling step along a Merkle inclusion proof path.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ProofStep {
    pub sibling: Digest256,
    pub side: HashSide,
}

/// Tamper-evident Merkle inclusion proof for a single mission step.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct InclusionProof {
    pub leaf_index: usize,
    pub leaf_hash: Digest256,
    pub steps: Vec<ProofStep>,
    pub root: Digest256,
}
