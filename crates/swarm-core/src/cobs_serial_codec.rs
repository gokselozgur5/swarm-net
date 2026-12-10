//! Consistent Overhead Byte Stuffing (COBS) serial telemetry codec.

use std::fmt;

/// Maximum raw payload bytes per COBS overhead block before a block split.
pub const COBS_MAX_BLOCK_LEN: usize = 254;

/// Configuration for COBS serial packet encoding and decoding.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CobsConfig {
    pub append_delimiter: bool,
    pub max_payload_bytes: usize,
}

impl Default for CobsConfig {
    fn default() -> Self {
        Self {
            append_delimiter: true,
            max_payload_bytes: 4096,
        }
    }
}

/// Errors returned when encoding or decoding COBS serial frames.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CobsError {
    PayloadTooLarge,
    EmptyEncodedFrame,
    UnexpectedZeroByte,
    TruncatedCodeBlock,
    TrailingBytesAfterDelimiter,
}

impl fmt::Display for CobsError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{self:?}")
    }
}

impl std::error::Error for CobsError {}

/// Validates that an encoded COBS slice contains no unexpected zero bytes
/// and that its leading code byte is non-zero.
pub fn validate_encoded_slice(encoded: &[u8]) -> Result<(), CobsError> {
    if encoded.is_empty() {
        return Err(CobsError::EmptyEncodedFrame);
    }
    if encoded.contains(&0) {
        return Err(CobsError::UnexpectedZeroByte);
    }
    Ok(())
}
