//! Lightweight frame authentication tag and replay-nonce window.
//!
//! Rust `AuthTag` is HMAC-SHA256 truncated to 64 bits over little-endian `nonce`
//! plus `payload`. Python `MeshCrypto` uses a separate HMAC frame encoding; the
//! two stay distinct protocols until they share one wire format.

/// Errors returned by mesh cryptographic checks.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CryptoError {
    /// Authentication tag does not match the expected value.
    InvalidTag,
    /// Nonce was already seen or is outside the replay window.
    ReplayDetected,
}

/// 64-bit keyed authentication tag for mesh frames.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AuthTag(pub u64);

/// Computes a 64-bit HMAC-SHA256 authentication tag over `nonce` and `payload`.
pub fn compute_tag(key: &[u8; 32], nonce: u64, payload: &[u8]) -> AuthTag {
    use hmac::{Hmac, Mac};
    use sha2::Sha256;
    let mut mac = Hmac::<Sha256>::new_from_slice(key).expect("HMAC accepts a 32-byte key");
    mac.update(&nonce.to_le_bytes());
    mac.update(payload);
    let digest = mac.finalize().into_bytes();
    AuthTag(u64::from_le_bytes(digest[..8].try_into().expect("8 bytes")))
}

/// Verifies `tag` against `key`, `nonce`, and `payload` in constant time.
pub fn verify_tag(
    key: &[u8; 32],
    nonce: u64,
    payload: &[u8],
    tag: AuthTag,
) -> Result<(), CryptoError> {
    let expected = compute_tag(key, nonce, payload);
    let mut diff = 0u64;
    for (a, b) in expected
        .0
        .to_le_bytes()
        .iter()
        .zip(tag.0.to_le_bytes().iter())
    {
        diff |= u64::from(a ^ b);
    }
    if diff == 0 {
        Ok(())
    } else {
        Err(CryptoError::InvalidTag)
    }
}

/// Sliding 64-nonce replay protection window.
#[derive(Debug, Clone, Default)]
pub struct ReplayWindow {
    highest: u64,
    bitmap: u64,
    initialized: bool,
}

impl ReplayWindow {
    /// Creates an empty replay window.
    pub fn new() -> Self {
        Self::default()
    }

    /// Returns the highest accepted nonce, if any.
    pub fn highest_nonce(&self) -> Option<u64> {
        self.initialized.then_some(self.highest)
    }

    /// Validates `nonce` against the window and records it if accepted.
    pub fn check_and_accept(&mut self, nonce: u64) -> Result<(), CryptoError> {
        if !self.initialized {
            self.initialized = true;
            self.highest = nonce;
            self.bitmap = 1;
            return Ok(());
        }
        if nonce > self.highest {
            let shift = nonce - self.highest;
            self.bitmap = if shift >= 64 { 0 } else { self.bitmap << shift };
            self.bitmap |= 1;
            self.highest = nonce;
            return Ok(());
        }
        let delta = self.highest - nonce;
        if delta >= 64 || (self.bitmap & (1u64 << delta)) != 0 {
            return Err(CryptoError::ReplayDetected);
        }
        self.bitmap |= 1u64 << delta;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tag_roundtrip_and_tamper_detection() {
        let key = [0x42u8; 32];
        let payload = b"swarm-frame-payload";
        let tag = compute_tag(&key, 7, payload);
        assert_eq!(verify_tag(&key, 7, payload, tag), Ok(()));
        assert_eq!(
            verify_tag(&key, 8, payload, tag),
            Err(CryptoError::InvalidTag)
        );
        assert_eq!(
            verify_tag(&key, 7, b"tampered", tag),
            Err(CryptoError::InvalidTag)
        );
        let bad_key = [0x99u8; 32];
        assert_eq!(
            verify_tag(&bad_key, 7, payload, tag),
            Err(CryptoError::InvalidTag)
        );
    }

    #[test]
    fn tag_forgery_from_single_honest_tag_is_rejected() {
        const FNV_PRIME: u64 = 0x100000001b3;
        let mut inv = FNV_PRIME;
        for _ in 0..6 {
            inv = inv.wrapping_mul(2u64.wrapping_sub(FNV_PRIME.wrapping_mul(inv)));
        }
        let undo = |state: u64, byte: u8| state.wrapping_mul(inv) ^ u64::from(byte);

        let key = [0x42u8; 32];
        let payload = b"swarm-frame-payload";
        let mut state = compute_tag(&key, 7, payload).0;
        for &b in payload.iter().rev() {
            state = undo(state, b);
        }
        for &b in 7u64.to_le_bytes().iter().rev() {
            state = undo(state, b);
        }
        let forged_nonce = 99u64;
        let forged_payload = b"divert-to-rogue-waypoint";
        for &b in forged_nonce
            .to_le_bytes()
            .iter()
            .chain(forged_payload.iter())
        {
            state ^= u64::from(b);
            state = state.wrapping_mul(FNV_PRIME);
        }
        let forged = AuthTag(state);
        assert_eq!(
            verify_tag(&key, forged_nonce, forged_payload, forged),
            Err(CryptoError::InvalidTag)
        );
    }

    #[test]
    fn replay_window_accepts_out_of_order_and_rejects_replays() {
        let mut win = ReplayWindow::new();
        assert_eq!(win.highest_nonce(), None);
        assert_eq!(win.check_and_accept(10), Ok(()));
        assert_eq!(win.highest_nonce(), Some(10));
        assert_eq!(win.check_and_accept(10), Err(CryptoError::ReplayDetected));
        assert_eq!(win.check_and_accept(5), Ok(()));
        assert_eq!(win.check_and_accept(5), Err(CryptoError::ReplayDetected));
        assert_eq!(win.check_and_accept(100), Ok(()));
        assert_eq!(win.highest_nonce(), Some(100));
        assert_eq!(win.check_and_accept(36), Err(CryptoError::ReplayDetected));
        assert_eq!(win.check_and_accept(37), Ok(()));
    }
}
