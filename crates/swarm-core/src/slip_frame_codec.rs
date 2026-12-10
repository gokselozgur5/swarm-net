//! RFC 1055 Serial Line IP (SLIP) byte-stuffing packet framer and unframer.

pub const SLIP_END: u8 = 0xC0;
pub const SLIP_ESC: u8 = 0xDB;
pub const SLIP_ESC_END: u8 = 0xDC;
pub const SLIP_ESC_ESC: u8 = 0xDD;

/// Errors returned during SLIP unframing.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SlipError {
    /// Encountered an escape byte followed by an invalid byte.
    InvalidEscapeByte(u8),
    /// Frame ended immediately after an escape byte.
    TrailingEscape,
}

/// Configuration for SLIP packet framing.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SlipConfig {
    /// Emit a leading END byte before payload bytes.
    pub leading_end: bool,
    /// Emit a trailing END byte after payload bytes.
    pub trailing_end: bool,
}

impl Default for SlipConfig {
    fn default() -> Self {
        Self {
            leading_end: true,
            trailing_end: true,
        }
    }
}

/// Maps an escaped byte following `SLIP_ESC` to its unescaped value.
pub fn decode_escape_byte(byte: u8) -> Result<u8, SlipError> {
    match byte {
        SLIP_ESC_END => Ok(SLIP_END),
        SLIP_ESC_ESC => Ok(SLIP_ESC),
        other => Err(SlipError::InvalidEscapeByte(other)),
    }
}

/// Frames a payload using RFC 1055 SLIP byte stuffing.
pub fn encode_slip(payload: &[u8], config: SlipConfig) -> Vec<u8> {
    let mut out = Vec::with_capacity(payload.len() + 2);
    if config.leading_end {
        out.push(SLIP_END);
    }
    for &byte in payload {
        match byte {
            SLIP_END => out.extend_from_slice(&[SLIP_ESC, SLIP_ESC_END]),
            SLIP_ESC => out.extend_from_slice(&[SLIP_ESC, SLIP_ESC_ESC]),
            other => out.push(other),
        }
    }
    if config.trailing_end {
        out.push(SLIP_END);
    }
    out
}

/// Unframes a single SLIP-encoded buffer into its raw payload bytes.
pub fn decode_slip(frame: &[u8]) -> Result<Vec<u8>, SlipError> {
    let mut out = Vec::with_capacity(frame.len());
    let mut escaped = false;
    for &byte in frame {
        if escaped {
            out.push(decode_escape_byte(byte)?);
            escaped = false;
        } else if byte == SLIP_ESC {
            escaped = true;
        } else if byte != SLIP_END {
            out.push(byte);
        }
    }
    if escaped {
        return Err(SlipError::TrailingEscape);
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn roundtrip_with_special_bytes() {
        let payload = [0x01, SLIP_END, 0x42, SLIP_ESC, 0xFF];
        let framed = encode_slip(&payload, SlipConfig::default());
        assert_eq!(
            framed,
            vec![
                SLIP_END,
                0x01,
                SLIP_ESC,
                SLIP_ESC_END,
                0x42,
                SLIP_ESC,
                SLIP_ESC_ESC,
                0xFF,
                SLIP_END
            ]
        );
        assert_eq!(decode_slip(&framed).unwrap(), payload);
    }

    #[test]
    fn empty_and_unframed_config() {
        let cfg = SlipConfig {
            leading_end: false,
            trailing_end: false,
        };
        assert_eq!(encode_slip(&[], cfg), Vec::<u8>::new());
        assert_eq!(
            decode_slip(&[SLIP_END, SLIP_END]).unwrap(),
            Vec::<u8>::new()
        );
    }

    #[test]
    fn rejects_malformed_escapes() {
        assert_eq!(
            decode_slip(&[SLIP_END, SLIP_ESC, 0x00, SLIP_END]),
            Err(SlipError::InvalidEscapeByte(0x00))
        );
        assert_eq!(
            decode_slip(&[SLIP_END, 0x10, SLIP_ESC]),
            Err(SlipError::TrailingEscape)
        );
    }
}
