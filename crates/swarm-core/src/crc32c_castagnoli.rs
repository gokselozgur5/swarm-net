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
