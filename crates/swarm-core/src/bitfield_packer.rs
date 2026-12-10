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

impl BitPacker {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn bit_len(&self) -> usize {
        self.bit_len
    }

    pub fn as_bytes(&self) -> &[u8] {
        &self.buf
    }

    pub fn into_bytes(self) -> Vec<u8> {
        self.buf
    }

    /// Pack `width` MSB-first bits of `value` into the stream.
    pub fn write_bits(&mut self, value: u64, width: u8) -> Result<(), BitfieldError> {
        validate_value(value, width)?;
        for shift in (0..width).rev() {
            let bit = ((value >> shift) & 1) as u8;
            let byte_idx = self.bit_len / 8;
            let bit_in_byte = 7 - (self.bit_len % 8);
            if byte_idx == self.buf.len() {
                self.buf.push(0);
            }
            self.buf[byte_idx] |= bit << bit_in_byte;
            self.bit_len += 1;
        }
        Ok(())
    }
}

/// MSB-first bit-stream unpacker for compact telemetry bitfields.
#[derive(Debug, Clone, Copy)]
pub struct BitUnpacker<'a> {
    buf: &'a [u8],
    bit_pos: usize,
}

impl<'a> BitUnpacker<'a> {
    pub fn new(buf: &'a [u8]) -> Self {
        Self { buf, bit_pos: 0 }
    }

    pub fn remaining_bits(&self) -> usize {
        self.buf.len() * 8 - self.bit_pos
    }

    /// Read `width` MSB-first bits from the stream as an unsigned integer.
    pub fn read_bits(&mut self, width: u8) -> Result<u64, BitfieldError> {
        validate_width(width)?;
        let needed = width as usize;
        let available = self.remaining_bits();
        if needed > available {
            return Err(BitfieldError::OutOfBounds { needed, available });
        }
        let mut out = 0u64;
        for _ in 0..needed {
            let byte_idx = self.bit_pos / 8;
            let bit_in_byte = 7 - (self.bit_pos % 8);
            let bit = ((self.buf[byte_idx] >> bit_in_byte) & 1) as u64;
            out = (out << 1) | bit;
            self.bit_pos += 1;
        }
        Ok(out)
    }
}
