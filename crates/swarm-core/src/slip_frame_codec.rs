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
