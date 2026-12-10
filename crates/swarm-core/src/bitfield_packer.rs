//! MSB-first arbitrary bit-width telemetry bitfield packer and unpacker.

use std::fmt;

/// Errors returned by bitfield packing and unpacking operations.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BitfieldError {
    InvalidWidth(u8),
    ValueOverflow { value: u64, width: u8 },
    OutOfBounds { needed: usize, available: usize },
}

impl fmt::Display for BitfieldError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidWidth(w) => write!(f, "bit width {w} must be in 1..=64"),
            Self::ValueOverflow { value, width } => {
                write!(f, "value {value} exceeds {width}-bit capacity")
            }
            Self::OutOfBounds { needed, available } => {
                write!(f, "need {needed} bits, only {available} available")
            }
        }
    }
}

impl std::error::Error for BitfieldError {}

pub(crate) fn validate_width(width: u8) -> Result<(), BitfieldError> {
    if !(1..=64).contains(&width) {
        return Err(BitfieldError::InvalidWidth(width));
    }
    Ok(())
}

pub(crate) fn validate_value(value: u64, width: u8) -> Result<(), BitfieldError> {
    validate_width(width)?;
    if width < 64 && value >= (1u64 << width) {
        return Err(BitfieldError::ValueOverflow { value, width });
    }
    Ok(())
}

/// MSB-first bit-stream packer for compact telemetry bitfields.
#[derive(Debug, Default, Clone, PartialEq, Eq)]
pub struct BitPacker {
    pub(crate) buf: Vec<u8>,
    pub(crate) bit_len: usize,
}
