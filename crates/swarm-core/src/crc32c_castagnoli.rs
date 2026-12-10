//! CRC-32C (Castagnoli) checksum and streaming integrity verifier.

/// Reflected Castagnoli polynomial (0x82F63B78).
pub const CRC32C_POLY: u32 = 0x82F6_3B78;

/// Standard initial CRC register value.
pub const CRC32C_INIT: u32 = 0xFFFF_FFFF;

/// Standard final XOR mask.
pub const CRC32C_XOR_OUT: u32 = 0xFFFF_FFFF;

/// Configuration for CRC-32C computation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Crc32cConfig {
    pub init: u32,
    pub xor_out: u32,
}

impl Default for Crc32cConfig {
    fn default() -> Self {
        Self {
            init: CRC32C_INIT,
            xor_out: CRC32C_XOR_OUT,
        }
    }
}

/// Streaming CRC-32C Castagnoli state.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Crc32cState {
    state: u32,
    config: Crc32cConfig,
}

impl Crc32cState {
    /// Creates a new streaming hasher with default configuration.
    pub fn new() -> Self {
        Self::with_config(Crc32cConfig::default())
    }

    /// Creates a new streaming hasher with custom configuration.
    pub fn with_config(config: Crc32cConfig) -> Self {
        Self {
            state: config.init,
            config,
        }
    }

    /// Resets the streaming state to the configured initial value.
    pub fn reset(&mut self) {
        self.state = self.config.init;
    }
}

impl Default for Crc32cState {
    fn default() -> Self {
        Self::new()
    }
}

const fn build_crc32c_table() -> [u32; 256] {
    let mut table = [0u32; 256];
    let mut i = 0;
    while i < 256 {
        let mut crc = i as u32;
        let mut j = 0;
        while j < 8 {
            crc = if (crc & 1) != 0 {
                (crc >> 1) ^ CRC32C_POLY
            } else {
                crc >> 1
            };
            j += 1;
        }
        table[i] = crc;
        i += 1;
    }
    table
}

const CRC32C_TABLE: [u32; 256] = build_crc32c_table();

impl Crc32cState {
    /// Feeds a byte slice into the streaming CRC-32C state.
    pub fn update(&mut self, data: &[u8]) {
        for &byte in data {
            let idx = ((self.state ^ u32::from(byte)) & 0xFF) as usize;
            self.state = (self.state >> 8) ^ CRC32C_TABLE[idx];
        }
    }

    /// Returns the finalized CRC-32C checksum.
    pub fn finalize(&self) -> u32 {
        self.state ^ self.config.xor_out
    }
}

/// Computes the CRC-32C Castagnoli checksum for a byte slice.
pub fn crc32c(data: &[u8]) -> u32 {
    let mut hasher = Crc32cState::new();
    hasher.update(data);
    hasher.finalize()
}

/// Verifies that a byte slice matches an expected CRC-32C checksum.
pub fn verify_crc32c(data: &[u8], expected: u32) -> bool {
    crc32c(data) == expected
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rfc3720_test_vector() {
        assert_eq!(crc32c(b"123456789"), 0xE306_9283);
    }

    #[test]
    fn empty_input_returns_zero() {
        assert_eq!(crc32c(b""), 0x0000_0000);
    }

    #[test]
    fn streaming_matches_one_shot() {
        let mut hasher = Crc32cState::new();
        hasher.update(b"1234");
        hasher.update(b"56789");
        assert_eq!(hasher.finalize(), 0xE306_9283);

        hasher.reset();
        hasher.update(b"123456789");
        assert_eq!(hasher.finalize(), 0xE306_9283);
    }

    #[test]
    fn verify_detects_corruption() {
        let payload = b"blackbox-frame-01";
        let checksum = crc32c(payload);
        assert!(verify_crc32c(payload, checksum));
        assert!(!verify_crc32c(b"blackbox-frame-02", checksum));
        assert!(!verify_crc32c(payload, checksum ^ 1));
    }
}
