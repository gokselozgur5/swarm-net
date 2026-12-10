//! RFC-style Fletcher-16 (mod 255) checksum, check-byte generator, and packet verifier.

/// Streaming state for incremental Fletcher-16 checksum computation.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Fletcher16State {
    sum1: u16,
    sum2: u16,
}

impl Fletcher16State {
    /// Creates a new zeroed Fletcher-16 streaming state.
    pub const fn new() -> Self {
        Self { sum1: 0, sum2: 0 }
    }

    /// Returns the current 16-bit checksum `(sum2 << 8) | sum1`.
    pub const fn digest(self) -> u16 {
        (self.sum2 << 8) | self.sum1
    }

    /// Resets the internal accumulators to zero.
    pub fn reset(&mut self) {
        self.sum1 = 0;
        self.sum2 = 0;
    }

    /// Feeds a byte slice into the Fletcher-16 accumulators.
    pub fn update(&mut self, data: &[u8]) {
        for &byte in data {
            self.sum1 = (self.sum1 + u16::from(byte)) % 255;
            self.sum2 = (self.sum2 + self.sum1) % 255;
        }
    }
}

/// Computes the 16-bit Fletcher-16 checksum over `data`.
pub fn fletcher16(data: &[u8]) -> u16 {
    let mut state = Fletcher16State::new();
    state.update(data);
    state.digest()
}

/// Computes the two check bytes `[c0, c1]` that yield a zero checksum when appended.
pub fn check_bytes(data: &[u8]) -> [u8; 2] {
    let digest = fletcher16(data);
    let f0 = digest & 0xff;
    let f1 = (digest >> 8) & 0xff;
    let c0 = (255 - ((f0 + f1) % 255)) % 255;
    let c1 = (255 - ((f0 + c0) % 255)) % 255;
    [c0 as u8, c1 as u8]
}

/// Verifies a packet ending with two Fletcher-16 check bytes.
pub fn verify_packet(packet: &[u8]) -> bool {
    packet.len() >= 2 && fletcher16(packet) == 0
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn standard_abcde_vector() {
        assert_eq!(fletcher16(b"abcde"), 0xC8F0);
    }

    #[test]
    fn streaming_matches_oneshot_and_resets() {
        let mut state = Fletcher16State::new();
        state.update(b"ab");
        state.update(b"cde");
        assert_eq!(state.digest(), 0xC8F0);
        state.reset();
        assert_eq!(state.digest(), 0);
    }

    #[test]
    fn check_bytes_append_and_verify() {
        let payload = b"uav-telemetry-frame";
        let cb = check_bytes(payload);
        let mut packet = payload.to_vec();
        packet.extend_from_slice(&cb);
        assert!(verify_packet(&packet));
        packet[3] ^= 0x01;
        assert!(!verify_packet(&packet));
        assert!(!verify_packet(&[0x00]));
    }
}
