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

/// Configuration for acoustic FSK framing, timing, and Doppler guards.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AcousticModemConfig {
    pub f0_hz: f64,
    pub f1_hz: f64,
    pub symbol_duration_s: f64,
    pub min_symbol_duration_s: f64,
    pub speed_of_sound_mps: f64,
    pub max_doppler_hz: f64,
    pub min_tone_spacing_hz: f64,
    pub preamble_len: usize,
    pub sync_word: u16,
    pub max_payload_len: usize,
}

impl Default for AcousticModemConfig {
    fn default() -> Self {
        Self {
            f0_hz: 12_000.0,
            f1_hz: 14_000.0,
            symbol_duration_s: 0.010,
            min_symbol_duration_s: 0.002,
            speed_of_sound_mps: 1_500.0,
            max_doppler_hz: 120.0,
            min_tone_spacing_hz: 400.0,
            preamble_len: 4,
            sync_word: DEFAULT_SYNC_WORD,
            max_payload_len: MAX_PAYLOAD_LEN,
        }
    }
}

/// Framed acoustic packet with node addressing, sequence number, and payload.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct AcousticPacket {
    pub src_id: u8,
    pub dst_id: u8,
    pub seq: u8,
    pub payload: Vec<u8>,
}

/// Computes CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF) over `data`.
pub fn crc16_ccitt(data: &[u8]) -> u16 {
    let mut crc: u16 = 0xFFFF;
    for &byte in data {
        crc ^= u16::from(byte) << 8;
        for _ in 0..8 {
            crc = if (crc & 0x8000) != 0 {
                (crc << 1) ^ 0x1021
            } else {
                crc << 1
            };
        }
    }
    crc
}

/// Computes acoustic Doppler frequency shift (Hz) for `relative_speed_mps`.
/// Positive `relative_speed_mps` indicates closing motion toward the receiver.
pub fn doppler_shift_hz(
    carrier_hz: f64,
    relative_speed_mps: f64,
    speed_of_sound_mps: f64,
) -> Result<f64, AcousticModemError> {
    if !carrier_hz.is_finite() || carrier_hz <= 0.0 {
        return Err(AcousticModemError::InvalidConfig("carrier_hz must be positive"));
    }
    if !speed_of_sound_mps.is_finite() || speed_of_sound_mps <= 0.0 {
        return Err(AcousticModemError::InvalidConfig("speed_of_sound_mps must be positive"));
    }
    if !relative_speed_mps.is_finite() || relative_speed_mps.abs() >= speed_of_sound_mps {
        return Err(AcousticModemError::InvalidConfig("relative speed must be subsonic"));
    }
    Ok(carrier_hz * (relative_speed_mps / speed_of_sound_mps))
}
