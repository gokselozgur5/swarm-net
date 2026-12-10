//! Intel HEX firmware-image record parser and encoder.

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RecordType {
    Data = 0x00,
    EndOfFile = 0x01,
    ExtendedSegmentAddress = 0x02,
    StartSegmentAddress = 0x03,
    ExtendedLinearAddress = 0x04,
    StartLinearAddress = 0x05,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct IntelHexRecord {
    pub byte_count: u8,
    pub address: u16,
    pub record_type: RecordType,
    pub data: Vec<u8>,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum IntelHexError {
    MissingStartCode,
    InvalidLength,
    InvalidHex,
    UnknownRecordType(u8),
    ChecksumMismatch { expected: u8, actual: u8 },
    DataTooLong,
}

/// Compute Intel HEX two's-complement checksum over raw record bytes.
pub fn compute_checksum(bytes: &[u8]) -> u8 {
    let sum = bytes.iter().fold(0u8, |acc, &b| acc.wrapping_add(b));
    (!sum).wrapping_add(1)
}
