//! Longitudinal Redundancy Check (LRC) and Modbus/ASCII hex-frame verifier.

/// Errors returned by LRC computation and ASCII hex-frame operations.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LrcError {
    EmptyPayload,
    OddHexLength,
    InvalidHexDigit,
    FrameTooShort,
    ChecksumMismatch { expected: u8, actual: u8 },
}

/// Validates that a raw payload slice is non-empty.
pub fn validate_payload(data: &[u8]) -> Result<(), LrcError> {
    if data.is_empty() {
        return Err(LrcError::EmptyPayload);
    }
    Ok(())
}

/// Decodes a 2-character ASCII hex byte pair into a `u8`.
pub fn decode_hex_pair(hi: u8, lo: u8) -> Result<u8, LrcError> {
    let high = hex_nibble(hi)?;
    let low = hex_nibble(lo)?;
    Ok((high << 4) | low)
}

fn hex_nibble(ch: u8) -> Result<u8, LrcError> {
    match ch {
        b'0'..=b'9' => Ok(ch - b'0'),
        b'A'..=b'F' => Ok(ch - b'A' + 10),
        b'a'..=b'f' => Ok(ch - b'a' + 10),
        _ => Err(LrcError::InvalidHexDigit),
    }
}
