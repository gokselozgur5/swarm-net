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

/// Encodes raw telemetry bytes into a zero-free COBS frame.
pub fn encode_cobs(payload: &[u8], cfg: CobsConfig) -> Result<Vec<u8>, CobsError> {
    if payload.len() > cfg.max_payload_bytes {
        return Err(CobsError::PayloadTooLarge);
    }
    let mut out = Vec::with_capacity(payload.len() + payload.len() / COBS_MAX_BLOCK_LEN + 3);
    out.push(0);
    let mut code_idx = 0usize;
    let mut code: u8 = 1;
    for &byte in payload {
        if byte == 0 {
            out[code_idx] = code;
            code_idx = out.len();
            out.push(0);
            code = 1;
        } else {
            out.push(byte);
            code += 1;
            if usize::from(code) == COBS_MAX_BLOCK_LEN + 1 {
                out[code_idx] = code;
                code_idx = out.len();
                out.push(0);
                code = 1;
            }
        }
    }
    out[code_idx] = code;
    if cfg.append_delimiter {
        out.push(0);
    }
    Ok(out)
}

/// Decodes a COBS-encoded frame (with optional trailing `0x00` delimiter) back into raw bytes.
pub fn decode_cobs(frame: &[u8], cfg: CobsConfig) -> Result<Vec<u8>, CobsError> {
    let encoded = match frame.iter().position(|&b| b == 0) {
        Some(pos) if pos + 1 == frame.len() => &frame[..pos],
        Some(_) => return Err(CobsError::TrailingBytesAfterDelimiter),
        None => frame,
    };
    validate_encoded_slice(encoded)?;
    let mut out = Vec::with_capacity(encoded.len());
    let mut idx = 0usize;
    while idx < encoded.len() {
        let code = usize::from(encoded[idx]);
        idx += 1;
        let data_len = code - 1;
        if idx + data_len > encoded.len() {
            return Err(CobsError::TruncatedCodeBlock);
        }
        out.extend_from_slice(&encoded[idx..idx + data_len]);
        idx += data_len;
        if code < COBS_MAX_BLOCK_LEN + 1 && idx < encoded.len() {
            out.push(0);
        }
    }
    if out.len() > cfg.max_payload_bytes {
        return Err(CobsError::PayloadTooLarge);
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn roundtrip_empty_and_zeros() {
        let cfg = CobsConfig::default();
        for payload in [
            b"".as_slice(),
            b"\x00",
            b"\x00\x00",
            b"\x11\x00\x22\x00\x33",
        ] {
            let enc = encode_cobs(payload, cfg).unwrap();
            assert_eq!(enc.last(), Some(&0));
            assert!(!enc[..enc.len() - 1].contains(&0));
            assert_eq!(decode_cobs(&enc, cfg).unwrap(), payload);
        }
    }

    #[test]
    fn roundtrip_254_byte_block_split() {
        let cfg = CobsConfig::default();
        let payload = vec![0xA5u8; 300];
        let enc = encode_cobs(&payload, cfg).unwrap();
        assert!(!enc[..enc.len() - 1].contains(&0));
        assert_eq!(decode_cobs(&enc, cfg).unwrap(), payload);
    }

    #[test]
    fn rejects_malformed_frames() {
        let cfg = CobsConfig::default();
        assert_eq!(decode_cobs(&[], cfg), Err(CobsError::EmptyEncodedFrame));
        assert_eq!(decode_cobs(&[0x00], cfg), Err(CobsError::EmptyEncodedFrame));
        assert_eq!(
            decode_cobs(&[0x02, 0x11, 0x00, 0x01], cfg),
            Err(CobsError::TrailingBytesAfterDelimiter)
        );
        assert_eq!(
            decode_cobs(&[0x04, 0x11, 0x22], cfg),
            Err(CobsError::TruncatedCodeBlock)
        );
    }
}
