//! Acoustic FSK packet framing with preamble, sync word, CRC-16, and Doppler guards.

use std::fmt;

pub const PREAMBLE_BYTE: u8 = 0xAA;
pub const DEFAULT_SYNC_WORD: u16 = 0x2DD4;
pub const MAX_PAYLOAD_LEN: usize = 255;

/// Errors returned by acoustic FSK framing, guard, and modulation operations.
#[derive(Debug, Clone, PartialEq)]
pub enum AcousticModemError {
    InvalidConfig(&'static str),
    EmptyPayload,
    PayloadTooLarge { len: usize, max: usize },
    SyncWordNotFound,
    TruncatedFrame,
    LengthMismatch { declared: usize, available: usize },
    CrcMismatch { expected: u16, actual: u16 },
    DopplerLimitExceeded { shift_hz: f64, max_hz: f64 },
    SymbolDurationTooShort { duration_s: f64, min_s: f64 },
    InsufficientToneSeparation { spacing_hz: f64, required_hz: f64 },
    InvalidSampleCount(usize),
}

impl fmt::Display for AcousticModemError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidConfig(msg) => write!(f, "invalid config: {msg}"),
            Self::EmptyPayload => f.write_str("payload cannot be empty"),
            Self::PayloadTooLarge { len, max } => write!(f, "payload {len} exceeds max {max}"),
            Self::SyncWordNotFound => f.write_str("sync word not found"),
            Self::TruncatedFrame => f.write_str("truncated acoustic frame"),
            Self::LengthMismatch { declared, available } => write!(f, "len {declared} != {available}"),
            Self::CrcMismatch { expected, actual } => write!(f, "crc 0x{expected:04x} != 0x{actual:04x}"),
            Self::DopplerLimitExceeded { shift_hz, max_hz } => write!(f, "doppler {shift_hz:.2} > {max_hz:.2} Hz"),
            Self::SymbolDurationTooShort { duration_s, min_s } => write!(f, "symbol {duration_s:.6} < {min_s:.6} s"),
            Self::InsufficientToneSeparation { spacing_hz, required_hz } => {
                write!(f, "spacing {spacing_hz:.2} < {required_hz:.2} Hz")
            }
            Self::InvalidSampleCount(n) => write!(f, "invalid sample count {n}"),
        }
    }
}

impl std::error::Error for AcousticModemError {}
