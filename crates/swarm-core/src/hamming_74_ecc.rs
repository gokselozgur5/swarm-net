//! Hamming(7,4) single-bit-error-correcting nibble codec for noisy RF telemetry headers.
//!
//! Bit layout (1-indexed positions 1..=7 mapped to bits 0..=6 of a `u8` codeword):
//! - Bit 0 (pos 1): parity p1 (covers pos 1, 3, 5, 7 -> bits 0, 2, 4, 6)
//! - Bit 1 (pos 2): parity p2 (covers pos 2, 3, 6, 7 -> bits 1, 2, 5, 6)
//! - Bit 2 (pos 3): data d0 (nibble bit 0)
//! - Bit 3 (pos 4): parity p4 (covers pos 4, 5, 6, 7 -> bits 3, 4, 5, 6)
//! - Bit 4 (pos 5): data d1 (nibble bit 1)
//! - Bit 5 (pos 6): data d2 (nibble bit 2)
//! - Bit 6 (pos 7): data d3 (nibble bit 3)

/// Maximum valid 4-bit data nibble value.
pub const MAX_NIBBLE: u8 = 0x0F;

/// Maximum valid 7-bit Hamming(7,4) codeword value.
pub const MAX_CODEWORD: u8 = 0x7F;

/// Errors returned by Hamming(7,4) encoding and decoding operations.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HammingError {
    /// Input nibble exceeds 4-bit range (> 15).
    NibbleOutOfRange(u8),
    /// Input codeword exceeds 7-bit range (> 127).
    CodewordOutOfRange(u8),
}

/// Result of decoding a 7-bit Hamming(7,4) codeword.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct HammingDecodeResult {
    /// Decoded 4-bit data nibble (0..=15).
    pub nibble: u8,
    /// 3-bit syndrome (0 means no error; 1..=7 is the 1-indexed flipped bit position).
    pub syndrome: u8,
    /// Whether a single-bit error was detected and corrected.
    pub corrected: bool,
}

/// Validates that `nibble` fits in 4 bits (`0..=15`).
pub fn validate_nibble(nibble: u8) -> Result<u8, HammingError> {
    if nibble > MAX_NIBBLE {
        return Err(HammingError::NibbleOutOfRange(nibble));
    }
    Ok(nibble)
}

/// Validates that `codeword` fits in 7 bits (`0..=127`).
pub fn validate_codeword(codeword: u8) -> Result<u8, HammingError> {
    if codeword > MAX_CODEWORD {
        return Err(HammingError::CodewordOutOfRange(codeword));
    }
    Ok(codeword)
}
