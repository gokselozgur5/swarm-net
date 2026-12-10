//! CRC-8/MAXIM-DOW (0x8C reflected) checksum, streaming updater, and frame verifier.

/// Reflected polynomial for CRC-8/MAXIM-DOW (normal 0x31, reflected 0x8C).
pub const CRC8_MAXIM_POLY: u8 = 0x8C;

/// Initial register value for CRC-8/MAXIM-DOW.
pub const CRC8_MAXIM_INIT: u8 = 0x00;

/// Streaming CRC-8/MAXIM-DOW checksum calculator.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Crc8MaximDallas {
    state: u8,
}

impl Default for Crc8MaximDallas {
    fn default() -> Self {
        Self::new()
    }
}

impl Crc8MaximDallas {
    /// Creates a new streaming CRC-8/MAXIM-DOW state initialized to zero.
    pub const fn new() -> Self {
        Self {
            state: CRC8_MAXIM_INIT,
        }
    }

    /// Resets the internal CRC state to the initial value.
    pub fn reset(&mut self) {
        self.state = CRC8_MAXIM_INIT;
    }

    /// Returns the current CRC-8/MAXIM-DOW digest without modifying state.
    pub const fn finalize(&self) -> u8 {
        self.state
    }
}
