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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn round_trip_unaligned_telemetry_fields() {
        let mut packer = BitPacker::new();
        packer.write_bits(0b101, 3).unwrap();
        packer.write_bits(0xABC, 12).unwrap();
        packer.write_bits(1, 1).unwrap();
        packer.write_bits(u64::MAX, 64).unwrap();
        assert_eq!(packer.bit_len(), 80);

        let bytes = packer.into_bytes();
        let mut unpacker = BitUnpacker::new(&bytes);
        assert_eq!(unpacker.read_bits(3).unwrap(), 0b101);
        assert_eq!(unpacker.read_bits(12).unwrap(), 0xABC);
        assert_eq!(unpacker.read_bits(1).unwrap(), 1);
        assert_eq!(unpacker.read_bits(64).unwrap(), u64::MAX);
        assert_eq!(unpacker.remaining_bits(), 0);
    }

    #[test]
    fn rejects_invalid_width_overflow_and_oob() {
        let mut packer = BitPacker::new();
        assert_eq!(packer.write_bits(0, 0), Err(BitfieldError::InvalidWidth(0)));
        assert_eq!(
            packer.write_bits(0, 65),
            Err(BitfieldError::InvalidWidth(65))
        );
        assert_eq!(
            packer.write_bits(16, 4),
            Err(BitfieldError::ValueOverflow {
                value: 16,
                width: 4
            })
        );
        let mut unpacker = BitUnpacker::new(&[0xFF]);
        assert_eq!(
            unpacker.read_bits(9),
            Err(BitfieldError::OutOfBounds {
                needed: 9,
                available: 8
            })
        );
    }
}
