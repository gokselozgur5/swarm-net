//! Deterministic mission plan Merkle tree and tamper-proof verifier.

use std::fmt;

use sha2::{Digest, Sha256};

use crate::mission_dsl::MissionStep;

/// A 256-bit SHA-256 cryptographic digest.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Digest256(pub [u8; 32]);

impl Digest256 {
    fn write_hex(&self, out: &mut impl fmt::Write) -> fmt::Result {
        const HEX: &[u8; 16] = b"0123456789abcdef";
        let mut buf = [0u8; 64];
        for (i, byte) in self.0.iter().enumerate() {
            buf[i * 2] = HEX[(byte >> 4) as usize];
            buf[i * 2 + 1] = HEX[(byte & 0xf) as usize];
        }
        let text = std::str::from_utf8(&buf).expect("hex digits are utf-8");
        out.write_str(text)
    }

    /// Returns the lowercase hexadecimal representation of the digest.
    pub fn to_hex(&self) -> String {
        let mut out = String::with_capacity(64);
        let _ = self.write_hex(&mut out);
        out
    }
}

impl fmt::Display for Digest256 {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        self.write_hex(f)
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
    ProofRootMismatch {
        expected: Digest256,
        actual: Digest256,
    },
    /// Step digest does not match the proof leaf digest.
    ProofLeafMismatch,
    /// Trusted archive size or position does not match the proof.
    InconsistentArchive,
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
            Self::InconsistentArchive => write!(f, "archive metadata does not match the proof"),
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

/// Version 0 is the bare Merkle digest and does not bind leaf count.
pub const CURRENT_DIGEST_VERSION: u32 = 0;
pub const ORDERED_COMMITMENT_VERSION: u32 = 1;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct OrderedCommitment {
    pub version: u32,
    pub leaf_count: usize,
    pub digest: Digest256,
}

const SHA256_INIT: [u32; 8] = [
    0x6a09_e667,
    0xbb67_ae85,
    0x3c6e_f372,
    0xa54f_f53a,
    0x510e_527f,
    0x9b05_688c,
    0x1f83_d9ab,
    0x5be0_cd19,
];

const SHA256_K: [u32; 64] = [
    0x428a_2f98,
    0x7137_4491,
    0xb5c0_fbcf,
    0xe9b5_dba5,
    0x3956_c25b,
    0x59f1_11f1,
    0x923f_82a4,
    0xab1c_5ed5,
    0xd807_aa98,
    0x1283_5b01,
    0x2431_85be,
    0x550c_7dc3,
    0x72be_5d74,
    0x80de_b1fe,
    0x9bdc_06a7,
    0xc19b_f174,
    0xe49b_69c1,
    0xefbe_4786,
    0x0fc1_9dc6,
    0x240c_a1cc,
    0x2de9_2c6f,
    0x4a74_84aa,
    0x5cb0_a9dc,
    0x76f9_88da,
    0x983e_5152,
    0xa831_c66d,
    0xb003_27c8,
    0xbf59_7fc7,
    0xc6e0_0bf3,
    0xd5a7_9147,
    0x06ca_6351,
    0x1429_2967,
    0x27b7_0a85,
    0x2e1b_2138,
    0x4d2c_6dfc,
    0x5338_0d13,
    0x650a_7354,
    0x766a_0abb,
    0x81c2_c92e,
    0x9272_2c85,
    0xa2bf_e8a1,
    0xa81a_664b,
    0xc24b_8b70,
    0xc76c_51a3,
    0xd192_e819,
    0xd699_0624,
    0xf40e_3585,
    0x106a_a070,
    0x19a4_c116,
    0x1e37_6c08,
    0x2748_774c,
    0x34b0_bcb5,
    0x391c_0cb3,
    0x4ed8_aa4a,
    0x5b9c_ca4f,
    0x682e_6ff3,
    0x748f_82ee,
    0x78a5_636f,
    0x84c8_7814,
    0x8cc7_0208,
    0x90be_fffa,
    0xa450_6ceb,
    0xbef9_a3f7,
    0xc671_78f2,
];

fn sha256_compress(state: &mut [u32; 8], block: &[u8; 64]) {
    let mut w = [0u32; 64];
    for (i, chunk) in block.chunks_exact(4).enumerate() {
        w[i] = u32::from_be_bytes([chunk[0], chunk[1], chunk[2], chunk[3]]);
    }
    for i in 16..64 {
        let s0 = w[i - 15].rotate_right(7) ^ w[i - 15].rotate_right(18) ^ (w[i - 15] >> 3);
        let s1 = w[i - 2].rotate_right(17) ^ w[i - 2].rotate_right(19) ^ (w[i - 2] >> 10);
        w[i] = w[i - 16]
            .wrapping_add(s0)
            .wrapping_add(w[i - 7])
            .wrapping_add(s1);
    }
    let [mut a, mut b, mut c, mut d, mut e, mut f, mut g, mut h] = *state;
    for i in 0..64 {
        let s1 = e.rotate_right(6) ^ e.rotate_right(11) ^ e.rotate_right(25);
        let ch = (e & f) ^ ((!e) & g);
        let t1 = h
            .wrapping_add(s1)
            .wrapping_add(ch)
            .wrapping_add(SHA256_K[i])
            .wrapping_add(w[i]);
        let s0 = a.rotate_right(2) ^ a.rotate_right(13) ^ a.rotate_right(22);
        let maj = (a & b) ^ (a & c) ^ (b & c);
        let t2 = s0.wrapping_add(maj);
        h = g;
        g = f;
        f = e;
        e = d.wrapping_add(t1);
        d = c;
        c = b;
        b = a;
        a = t1.wrapping_add(t2);
    }
    for (dst, src) in state.iter_mut().zip([a, b, c, d, e, f, g, h]) {
        *dst = dst.wrapping_add(src);
    }
}

fn copy_span(dst: &mut [u8], a: &[u8], b: &[u8], src: usize) {
    let n_a = if src < a.len() {
        (a.len() - src).min(dst.len())
    } else {
        0
    };
    if n_a > 0 {
        dst[..n_a].copy_from_slice(&a[src..src + n_a]);
    }
    if n_a == dst.len() {
        return;
    }
    let off = src.saturating_sub(a.len());
    let n_b = dst.len() - n_a;
    dst[n_a..].copy_from_slice(&b[off..off + n_b]);
}

fn sha256_state(a: &[u8], b: &[u8]) -> [u32; 8] {
    let total = a.len() + b.len();
    let mut state = SHA256_INIT;
    let mut block = [0u8; 64];
    let mut off = 0usize;
    while off + 64 <= total {
        copy_span(&mut block, a, b, off);
        sha256_compress(&mut state, &block);
        off += 64;
    }
    block.fill(0);
    let rem = total - off;
    if rem > 0 {
        copy_span(&mut block[..rem], a, b, off);
    }
    block[rem] = 0x80;
    if rem >= 56 {
        sha256_compress(&mut state, &block);
        block.fill(0);
    }
    block[56..].copy_from_slice(&(total as u64).wrapping_mul(8).to_be_bytes());
    sha256_compress(&mut state, &block);
    state
}

fn digest_from_state(state: [u32; 8]) -> Digest256 {
    let mut out = [0u8; 32];
    for (dst, word) in out.chunks_exact_mut(4).zip(state) {
        dst.copy_from_slice(&word.to_be_bytes());
    }
    Digest256(out)
}

/// Computes the SHA-256 digest of `data`.
pub fn sha256_digest(data: &[u8]) -> Digest256 {
    Digest256(Sha256::digest(data).into())
}

/// Computes a domain-separated Merkle leaf digest (`0x00 || payload`).
pub fn hash_leaf_bytes(payload: &[u8]) -> Digest256 {
    let mut hasher = Sha256::new();
    hasher.update([0x00]);
    hasher.update(payload);
    Digest256(hasher.finalize().into())
}

/// Computes a domain-separated internal Merkle node digest (`0x01 || left || right`).
pub fn hash_internal_nodes(left: Digest256, right: Digest256) -> Digest256 {
    let mut hasher = Sha256::new();
    hasher.update([0x01]);
    hasher.update(left.0);
    hasher.update(right.0);
    Digest256(hasher.finalize().into())
}

fn push_canonical_f64(
    out: &mut Vec<u8>,
    value: f64,
    field: &str,
) -> Result<(), MissionChecksumError> {
    if !value.is_finite() {
        return Err(MissionChecksumError::InvalidStepData(format!(
            "non-finite {field}"
        )));
    }
    let normalized = if value == 0.0 { 0.0 } else { value };
    out.extend_from_slice(&normalized.to_le_bytes());
    Ok(())
}

/// Encodes a [`MissionStep`] into a deterministic canonical byte sequence.
pub fn canonical_step_bytes(step: &MissionStep) -> Result<Vec<u8>, MissionChecksumError> {
    let mut out = Vec::with_capacity(33);
    match *step {
        MissionStep::Takeoff { altitude_m } => {
            out.push(0x01);
            push_canonical_f64(&mut out, altitude_m, "altitude_m")?;
        }
        MissionStep::Waypoint { x, y, z, speed_mps } => {
            out.push(0x02);
            push_canonical_f64(&mut out, x, "x")?;
            push_canonical_f64(&mut out, y, "y")?;
            push_canonical_f64(&mut out, z, "z")?;
            push_canonical_f64(&mut out, speed_mps, "speed_mps")?;
        }
        MissionStep::Hover { duration_s } => {
            out.push(0x03);
            push_canonical_f64(&mut out, duration_s, "duration_s")?;
        }
        MissionStep::Land => out.push(0x04),
        MissionStep::Rtl => out.push(0x05),
    }
    Ok(out)
}

/// Computes the domain-separated Merkle leaf digest for a [`MissionStep`].
pub fn hash_mission_step(step: &MissionStep) -> Result<Digest256, MissionChecksumError> {
    let bytes = canonical_step_bytes(step)?;
    Ok(hash_leaf_bytes(&bytes))
}

/// Deterministic binary Merkle tree over a sequence of mission steps.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct MissionMerkleTree {
    levels: Vec<Vec<Digest256>>,
}

impl MissionMerkleTree {
    /// Builds a Merkle tree from precomputed leaf digests.
    pub fn from_leaves(leaves: Vec<Digest256>) -> Result<Self, MissionChecksumError> {
        if leaves.is_empty() {
            return Err(MissionChecksumError::EmptyMission);
        }
        let mut levels = vec![leaves];
        while levels.last().expect("levels non-empty").len() > 1 {
            let current = levels.last().expect("levels non-empty");
            let mut next = Vec::with_capacity((current.len() + 1) / 2);
            for pair in current.chunks(2) {
                let left = pair[0];
                let right = if pair.len() == 2 { pair[1] } else { pair[0] };
                next.push(hash_internal_nodes(left, right));
            }
            levels.push(next);
        }
        Ok(Self { levels })
    }

    /// Builds a Merkle tree from canonicalized [`MissionStep`] entries.
    pub fn from_steps(steps: &[MissionStep]) -> Result<Self, MissionChecksumError> {
        let leaves = steps
            .iter()
            .map(hash_mission_step)
            .collect::<Result<Vec<_>, _>>()?;
        Self::from_leaves(leaves)
    }

    /// Returns the Merkle root digest for the entire mission plan.
    pub fn root(&self) -> Digest256 {
        self.levels.last().expect("levels non-empty")[0]
    }

    pub fn ordered_commitment(&self) -> OrderedCommitment {
        OrderedCommitment {
            version: ORDERED_COMMITMENT_VERSION,
            leaf_count: self.leaf_count(),
            digest: self.root(),
        }
    }

    /// Returns the number of leaves in the mission plan.
    pub fn leaf_count(&self) -> usize {
        self.levels[0].len()
    }

    /// Returns all leaf digests in mission execution order.
    pub fn leaves(&self) -> &[Digest256] {
        &self.levels[0]
    }

    /// Generates a Merkle inclusion proof for the leaf at `leaf_index`.
    pub fn generate_proof(
        &self,
        leaf_index: usize,
    ) -> Result<InclusionProof, MissionChecksumError> {
        let len = self.leaf_count();
        if leaf_index >= len {
            return Err(MissionChecksumError::IndexOutOfBounds {
                index: leaf_index,
                len,
            });
        }
        let mut idx = leaf_index;
        let mut steps = Vec::with_capacity(self.levels.len().saturating_sub(1));
        for level in &self.levels[..self.levels.len() - 1] {
            let is_left = idx % 2 == 0;
            let sibling_idx = if is_left { idx + 1 } else { idx - 1 };
            let sibling = if sibling_idx < level.len() {
                level[sibling_idx]
            } else {
                level[idx]
            };
            let side = if is_left {
                HashSide::Right
            } else {
                HashSide::Left
            };
            steps.push(ProofStep { sibling, side });
            idx /= 2;
        }
        Ok(InclusionProof {
            leaf_index,
            leaf_hash: self.levels[0][leaf_index],
            steps,
            root: self.root(),
        })
    }
}

/// Verifies that `proof` folds cleanly up to `proof.root`.
pub fn verify_proof(proof: &InclusionProof) -> Result<(), MissionChecksumError> {
    let mut current = proof.leaf_hash;
    for step in &proof.steps {
        current = match step.side {
            HashSide::Left => hash_internal_nodes(step.sibling, current),
            HashSide::Right => hash_internal_nodes(current, step.sibling),
        };
    }
    if current != proof.root {
        return Err(MissionChecksumError::ProofRootMismatch {
            expected: proof.root,
            actual: current,
        });
    }
    Ok(())
}

/// Verifies a [`MissionStep`] against an [`InclusionProof`] and trusted `expected_root`.
pub fn verify_step(
    step: &MissionStep,
    proof: &InclusionProof,
    expected_root: Digest256,
) -> Result<(), MissionChecksumError> {
    if proof.root != expected_root {
        return Err(MissionChecksumError::ProofRootMismatch {
            expected: expected_root,
            actual: proof.root,
        });
    }
    if hash_mission_step(step)? != proof.leaf_hash {
        return Err(MissionChecksumError::ProofLeafMismatch);
    }
    verify_proof(proof)
}

/// Encode a commitment as `v<version>:<count>:<hex>` so it is not a bare digest.
pub fn encode_ordered_commitment(commitment: &OrderedCommitment) -> String {
    format!(
        "v{}:{}:{}",
        commitment.version, commitment.leaf_count, commitment.digest
    )
}

/// Read version 0 (64 hex). It checks the Merkle root and does not bind leaf count or position.
pub fn read_current_digest(value: &str) -> Option<Digest256> {
    if value.len() != 64 || !value.bytes().all(|b| b.is_ascii_hexdigit()) {
        return None;
    }
    let mut out = [0u8; 32];
    for i in 0..32 {
        out[i] = u8::from_str_radix(&value[i * 2..i * 2 + 2], 16).ok()?;
    }
    Some(Digest256(out))
}

const fn merkle_depth(count: usize) -> usize {
    (usize::BITS - count.saturating_sub(1).leading_zeros()) as usize
}

pub fn verify_ordered_step(
    step: &MissionStep,
    proof: &InclusionProof,
    commitment: &OrderedCommitment,
    trusted_index: usize,
    trusted_count: usize,
) -> Result<(), MissionChecksumError> {
    let metadata_ok = commitment.version == ORDERED_COMMITMENT_VERSION
        && commitment.leaf_count == trusted_count
        && trusted_index < trusted_count
        && proof.leaf_index == trusted_index
        && proof.steps.len() == merkle_depth(trusted_count);
    if !metadata_ok {
        return Err(MissionChecksumError::InconsistentArchive);
    }
    let mut position = trusted_index;
    for proof_step in &proof.steps {
        let sibling_is_left = matches!(proof_step.side, HashSide::Left);
        if sibling_is_left != (position % 2 == 1) {
            return Err(MissionChecksumError::InconsistentArchive);
        }
        position /= 2;
    }
    verify_step(step, proof, commitment.digest)
}

/// Recomputes the Merkle root of `steps` and checks it against `expected_root`.
pub fn verify_mission(
    steps: &[MissionStep],
    expected_root: Digest256,
) -> Result<(), MissionChecksumError> {
    let actual = MissionMerkleTree::from_steps(steps)?.root();
    if actual != expected_root {
        return Err(MissionChecksumError::ProofRootMismatch {
            expected: expected_root,
            actual,
        });
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn archive_depth_covers_the_full_count_width() {
        const MAX_DEPTH: usize = merkle_depth(usize::MAX);
        assert_eq!(MAX_DEPTH, usize::BITS as usize);
        for (count, depth) in [(0, 0), (1, 0), (2, 1), (3, 2), (4, 2), (5, 3)] {
            assert_eq!(merkle_depth(count), depth);
        }
    }

    #[test]
    fn sha256_matches_nist_vectors() {
        assert_eq!(
            sha256_digest(b"").to_hex(),
            "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855"
        );
        assert_eq!(
            sha256_digest(b"abc").to_hex(),
            "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad"
        );
    }

    #[test]
    fn canonical_encoding_normalizes_zero_and_rejects_non_finite() {
        let neg = MissionStep::Waypoint {
            x: -0.0,
            y: 10.0,
            z: 5.0,
            speed_mps: 3.0,
        };
        let pos = MissionStep::Waypoint {
            x: 0.0,
            y: 10.0,
            z: 5.0,
            speed_mps: 3.0,
        };
        assert_eq!(
            canonical_step_bytes(&neg).unwrap(),
            canonical_step_bytes(&pos).unwrap()
        );
        assert_eq!(
            hash_mission_step(&neg).unwrap(),
            hash_mission_step(&pos).unwrap()
        );
        let bad = MissionStep::Takeoff {
            altitude_m: f64::NAN,
        };
        assert!(matches!(
            canonical_step_bytes(&bad),
            Err(MissionChecksumError::InvalidStepData(_))
        ));
        let leaf = hash_leaf_bytes(&[0u8; 64]);
        let node = hash_internal_nodes(Digest256([0u8; 32]), Digest256([0u8; 32]));
        assert_ne!(leaf, node);
    }

    fn sample_mission() -> Vec<MissionStep> {
        vec![
            MissionStep::Takeoff { altitude_m: 15.0 },
            MissionStep::Waypoint {
                x: 10.0,
                y: 20.0,
                z: 15.0,
                speed_mps: 5.0,
            },
            MissionStep::Hover { duration_s: 3.0 },
            MissionStep::Waypoint {
                x: 0.0,
                y: 0.0,
                z: 15.0,
                speed_mps: 4.0,
            },
            MissionStep::Rtl,
        ]
    }

    #[test]
    fn merkle_proof_roundtrip_single_and_odd_leaf_counts() {
        assert_eq!(
            MissionMerkleTree::from_steps(&[]).unwrap_err(),
            MissionChecksumError::EmptyMission
        );
        let single = MissionMerkleTree::from_steps(&[MissionStep::Land]).unwrap();
        assert_eq!(single.leaf_count(), 1);
        let single_proof = single.generate_proof(0).unwrap();
        assert!(single_proof.steps.is_empty());
        assert_eq!(
            verify_step(&MissionStep::Land, &single_proof, single.root()),
            Ok(())
        );

        let steps = sample_mission();
        let tree = MissionMerkleTree::from_steps(&steps).unwrap();
        assert_eq!(verify_mission(&steps, tree.root()), Ok(()));
        for (idx, step) in steps.iter().enumerate() {
            let proof = tree.generate_proof(idx).unwrap();
            assert_eq!(verify_step(step, &proof, tree.root()), Ok(()));
        }
        assert!(matches!(
            tree.generate_proof(steps.len()),
            Err(MissionChecksumError::IndexOutOfBounds { .. })
        ));
    }

    #[test]
    fn tampered_step_order_sibling_and_root_fail_verification() {
        let mut steps = sample_mission();
        let tree = MissionMerkleTree::from_steps(&steps).unwrap();
        let mut proof = tree.generate_proof(1).unwrap();
        let forged = MissionStep::Waypoint {
            x: 10.0,
            y: 20.0,
            z: 15.0,
            speed_mps: 6.0,
        };
        assert_eq!(
            verify_step(&forged, &proof, tree.root()),
            Err(MissionChecksumError::ProofLeafMismatch)
        );
        assert!(matches!(
            verify_step(&steps[1], &proof, Digest256([0xff; 32])),
            Err(MissionChecksumError::ProofRootMismatch { .. })
        ));
        proof.steps[0].sibling.0[0] ^= 0x01;
        assert!(matches!(
            verify_proof(&proof),
            Err(MissionChecksumError::ProofRootMismatch { .. })
        ));
        steps.swap(1, 2);
        assert!(matches!(
            verify_mission(&steps, tree.root()),
            Err(MissionChecksumError::ProofRootMismatch { .. })
        ));
    }

    #[test]
    fn zero_and_high_bytes_share_lowercase_hex() {
        use std::fmt::Write as _;
        let zero = Digest256([0; 32]);
        let zeros = "0".repeat(64);
        assert_eq!(zero.to_hex(), zeros);
        let mut dest = String::with_capacity(64);
        write!(&mut dest, "{zero}").unwrap();
        assert_eq!(dest, zeros);
        let mixed = Digest256([
            0x00, 0x0a, 0x7f, 0x80, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
            0, 0, 0, 0, 0, 0, 0xff,
        ]);
        let hex = "000a7f80000000000000000000000000000000000000000000000000000000ff";
        assert_eq!(mixed.to_hex(), hex);
        dest.clear();
        write!(&mut dest, "{mixed}").unwrap();
        assert_eq!(dest, mixed.to_hex());
    }

    struct RejectWrite;

    impl std::fmt::Write for RejectWrite {
        fn write_str(&mut self, _: &str) -> std::fmt::Result {
            Err(std::fmt::Error)
        }
    }

    #[test]
    fn reserved_format_allocates_nothing_and_write_errors_propagate() {
        use std::fmt::Write as _;
        let digest = Digest256([
            0x00, 0x80, 0xff, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
            0, 0, 0, 0, 0, 0,
        ]);
        let mut dest = String::with_capacity(64);
        for _ in 0..8 {
            dest.clear();
            write!(&mut dest, "{digest}").unwrap();
        }
        crate::test_alloc::reset();
        for _ in 0..64 {
            dest.clear();
            write!(&mut dest, "{digest}").unwrap();
        }
        assert_eq!(crate::test_alloc::requests(), 0);
        assert!(write!(&mut RejectWrite, "{digest}").is_err());
    }

    #[test]
    fn padding_edges_and_prefixed_leaf_keep_reference_digests() {
        let edges = [
            (
                55usize,
                "463eb28e72f82e0a96c0a4cc53690c571281131f672aa229e0d45ae59b598b59",
            ),
            (
                56,
                "da2ae4d6b36748f2a318f23e7ab1dfdf45acdc9d049bd80e59de82a60895f562",
            ),
            (
                63,
                "29af2686fd53374a36b0846694cc342177e428d1647515f078784d69cdb9e488",
            ),
            (
                64,
                "fdeab9acf3710362bd2658cdc9a29e8f9c757fcf9811603a8c447cd1d9151108",
            ),
            (
                65,
                "4bfd2c8b6f1eec7a2afeb48b934ee4b2694182027e6d0fc075074f2fabb31781",
            ),
        ];
        for (len, hex) in edges {
            let data: Vec<u8> = (0..len).map(|i| i as u8).collect();
            assert_eq!(sha256_digest(&data).to_hex(), hex);
        }
        let multi: Vec<u8> = (0..128).map(|i| i as u8).collect();
        assert_eq!(
            sha256_digest(&multi).to_hex(),
            "471fb943aa23c511f6f72f8d1652d9c880cfa392ad80503120547703e56a2be5"
        );
        assert_eq!(
            hash_leaf_bytes(&[0u8; 64]).to_hex(),
            "98ce42deef51d40269d542f5314bef2c7468d401ad5d85168bfab4c0108f75f7"
        );
    }

    #[test]
    fn preallocated_leaf_hash_storage_does_not_scale_with_payload() {
        let payload = vec![0x5au8; 2 * 1024 * 1024];
        crate::test_alloc::reset();
        let one_mib = hash_leaf_bytes(&payload[..1024 * 1024]);
        let one_mib_requests = crate::test_alloc::requests();
        crate::test_alloc::reset();
        let two_mib = hash_leaf_bytes(&payload);
        let two_mib_requests = crate::test_alloc::requests();
        assert_eq!(one_mib_requests, 0);
        assert_eq!(two_mib_requests, 0);
        assert_ne!(one_mib, two_mib);
    }

    const LAND_DIGEST: &str = "4f35212d12f9ad2036492c95f1fe79baf4ec7bd9bef3dffa7579f2293ff546a4";
    const LAND_COMMITMENT: &str =
        "v1:1:4f35212d12f9ad2036492c95f1fe79baf4ec7bd9bef3dffa7579f2293ff546a4";

    #[test]
    fn current_digest_format_and_commitment_golden() {
        assert_eq!(CURRENT_DIGEST_VERSION, 0);
        let tree = MissionMerkleTree::from_steps(&[MissionStep::Land]).unwrap();
        let commitment = tree.ordered_commitment();
        assert_eq!(commitment.leaf_count, 1);
        assert_eq!(encode_ordered_commitment(&commitment), LAND_COMMITMENT);
        assert_eq!(read_current_digest(LAND_DIGEST).unwrap(), tree.root());
        assert!(read_current_digest(LAND_COMMITMENT).is_none());
    }

    #[test]
    fn ordered_proofs_bind_trusted_size_and_position() {
        let archives = [
            vec![MissionStep::Land],
            vec![MissionStep::Takeoff { altitude_m: 15.0 }, MissionStep::Land],
            vec![
                MissionStep::Takeoff { altitude_m: 15.0 },
                MissionStep::Hover { duration_s: 3.0 },
                MissionStep::Land,
            ],
        ];
        for steps in archives {
            let tree = MissionMerkleTree::from_steps(&steps).unwrap();
            let commitment = tree.ordered_commitment();
            assert_eq!(commitment.leaf_count, steps.len());
            for (idx, step) in steps.iter().enumerate() {
                let proof = tree.generate_proof(idx).unwrap();
                assert_eq!(
                    verify_ordered_step(step, &proof, &commitment, idx, steps.len()),
                    Ok(())
                );
            }
        }
    }

    #[test]
    fn ordered_verification_rejects_inconsistent_metadata() {
        let three = vec![
            MissionStep::Takeoff { altitude_m: 15.0 },
            MissionStep::Hover { duration_s: 3.0 },
            MissionStep::Land,
        ];
        let mut four = three.clone();
        four.push(MissionStep::Land);
        let short_tree = MissionMerkleTree::from_steps(&three).unwrap();
        let long_tree = MissionMerkleTree::from_steps(&four).unwrap();
        assert_eq!(short_tree.root(), long_tree.root());
        let proof = short_tree.generate_proof(0).unwrap();
        let err = verify_ordered_step(&three[0], &proof, &long_tree.ordered_commitment(), 0, 3);
        assert_eq!(err, Err(MissionChecksumError::InconsistentArchive));
    }
}
