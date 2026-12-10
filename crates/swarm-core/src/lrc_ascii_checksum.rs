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

/// Computes the 8-bit two's-complement Longitudinal Redundancy Check (LRC).
pub fn compute_lrc(data: &[u8]) -> Result<u8, LrcError> {
    validate_payload(data)?;
    let sum = data.iter().fold(0u8, |acc, &b| acc.wrapping_add(b));
    Ok((!sum).wrapping_add(1))
}

/// Appends the LRC byte to `data` and returns the new frame.
pub fn append_lrc(data: &[u8]) -> Result<Vec<u8>, LrcError> {
    let lrc = compute_lrc(data)?;
    let mut out = Vec::with_capacity(data.len() + 1);
    out.extend_from_slice(data);
    out.push(lrc);
    Ok(out)
}

/// Verifies a raw frame whose last byte is the LRC checksum.
pub fn verify_lrc(frame: &[u8]) -> Result<&[u8], LrcError> {
    if frame.len() < 2 {
        return Err(LrcError::FrameTooShort);
    }
    let (payload, lrc_slice) = frame.split_at(frame.len() - 1);
    let expected = compute_lrc(payload)?;
    let actual = lrc_slice[0];
    if expected != actual {
        return Err(LrcError::ChecksumMismatch { expected, actual });
    }
    Ok(payload)
}

/// Encodes `data` with its LRC as uppercase ASCII hex pairs.
pub fn encode_ascii_frame(data: &[u8]) -> Result<String, LrcError> {
    let frame = append_lrc(data)?;
    let mut out = String::with_capacity(frame.len() * 2);
    for byte in frame {
        use core::fmt::Write;
        let _ = write!(out, "{:02X}", byte);
    }
    Ok(out)
}

/// Decodes an ASCII hex frame, verifies its LRC, and returns the payload bytes.
pub fn verify_ascii_frame(hex_frame: &[u8]) -> Result<Vec<u8>, LrcError> {
    if hex_frame.len() % 2 != 0 {
        return Err(LrcError::OddHexLength);
    }
    if hex_frame.len() < 4 {
        return Err(LrcError::FrameTooShort);
    }
    let mut bytes = Vec::with_capacity(hex_frame.len() / 2);
    for pair in hex_frame.chunks_exact(2) {
        bytes.push(decode_hex_pair(pair[0], pair[1])?);
    }
    let payload = verify_lrc(&bytes)?;
    Ok(payload.to_vec())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn compute_and_verify_modbus_lrc() {
        let data = [0x01u8, 0x03, 0x00, 0x00, 0x00, 0x0A];
        let lrc = compute_lrc(&data).unwrap();
        assert_eq!(lrc, 0xF2);
        let framed = append_lrc(&data).unwrap();
        assert_eq!(verify_lrc(&framed).unwrap(), &data);
    }

    #[test]
    fn encode_and_verify_ascii_roundtrip() {
        let data = [0x11u8, 0x03, 0x00, 0x6B, 0x00, 0x03];
        let hex = encode_ascii_frame(&data).unwrap();
        assert_eq!(hex, "1103006B00037E");
        assert_eq!(verify_ascii_frame(hex.as_bytes()).unwrap(), data);
        assert_eq!(verify_ascii_frame(b"1103006b00037e").unwrap(), data);
    }

    #[test]
    fn rejects_invalid_inputs_and_mismatches() {
        assert_eq!(compute_lrc(&[]), Err(LrcError::EmptyPayload));
        assert_eq!(verify_lrc(&[0x01]), Err(LrcError::FrameTooShort));
        assert_eq!(
            verify_lrc(&[0x01, 0x00]),
            Err(LrcError::ChecksumMismatch {
                expected: 0xFF,
                actual: 0x00,
            })
        );
        assert_eq!(verify_ascii_frame(b"110"), Err(LrcError::OddHexLength));
        assert_eq!(verify_ascii_frame(b"11"), Err(LrcError::FrameTooShort));
        assert_eq!(verify_ascii_frame(b"11ZZ"), Err(LrcError::InvalidHexDigit));
    }
}
