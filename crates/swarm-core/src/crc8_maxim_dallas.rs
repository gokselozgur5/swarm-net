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

    /// Feeds a single byte into the reflected 0x8C CRC-8/MAXIM-DOW accumulator.
    pub fn update_byte(&mut self, byte: u8) {
        let mut crc = self.state ^ byte;
        for _ in 0..8 {
            if (crc & 0x01) != 0 {
                crc = (crc >> 1) ^ CRC8_MAXIM_POLY;
            } else {
                crc >>= 1;
            }
        }
        self.state = crc;
    }

    /// Feeds a byte slice into the CRC-8/MAXIM-DOW accumulator.
    pub fn update(&mut self, data: &[u8]) {
        for &byte in data {
            self.update_byte(byte);
        }
    }
}

/// Computes the CRC-8/MAXIM-DOW checksum for a byte slice.
pub fn crc8_maxim_dallas(data: &[u8]) -> u8 {
    let mut hasher = Crc8MaximDallas::new();
    hasher.update(data);
    hasher.finalize()
}

/// Verifies a frame whose last byte is its CRC-8/MAXIM-DOW checksum.
/// Returns `false` if the frame is empty.
pub fn verify_crc8_maxim_dallas(frame: &[u8]) -> bool {
    let Some((&expected, payload)) = frame.split_last() else {
        return false;
    };
    crc8_maxim_dallas(payload) == expected
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn check_standard_vector_123456789() {
        assert_eq!(crc8_maxim_dallas(b"123456789"), 0xA1);
    }

    #[test]
    fn check_empty_and_streaming_reset() {
        let mut crc = Crc8MaximDallas::default();
        assert_eq!(crc.finalize(), 0x00);
        crc.update(b"1234");
        crc.update(b"56789");
        assert_eq!(crc.finalize(), 0xA1);
        crc.reset();
        assert_eq!(crc.finalize(), 0x00);
    }

    #[test]
    fn verify_valid_corrupt_and_empty_frames() {
        let payload = [0x28, 0xFF, 0x4C, 0x01, 0x00, 0x00, 0x00];
        let mut frame = payload.to_vec();
        frame.push(crc8_maxim_dallas(&payload));
        assert!(verify_crc8_maxim_dallas(&frame));

        frame[2] ^= 0x01;
        assert!(!verify_crc8_maxim_dallas(&frame));
        assert!(!verify_crc8_maxim_dallas(&[]));
    }
}
