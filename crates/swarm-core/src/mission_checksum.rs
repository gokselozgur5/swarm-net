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
