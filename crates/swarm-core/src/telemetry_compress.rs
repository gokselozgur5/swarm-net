//! Lossless delta-varint and ZigZag telemetry frame compressor.

use std::fmt;

pub const FRAME_MAGIC: [u8; 4] = *b"SWTC";
pub const FRAME_VERSION: u8 = 1;

/// Errors returned while compressing or decompressing telemetry frames.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TelemetryCompressError {
    EmptyInput,
    InvalidHeader,
    UnsupportedVersion(u8),
    TruncatedFrame,
    VarintOverflow,
    NumericOverflow,
    TrailingBytes,
}

impl fmt::Display for TelemetryCompressError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::EmptyInput => f.write_str("cannot encode or decode an empty frame"),
            Self::InvalidHeader => f.write_str("invalid telemetry frame magic header"),
            Self::UnsupportedVersion(v) => write!(f, "unsupported frame version {v}"),
            Self::TruncatedFrame => f.write_str("telemetry frame ended unexpectedly"),
            Self::VarintOverflow => f.write_str("varint exceeds 64-bit integer range"),
            Self::NumericOverflow => f.write_str("delta or sample value out of integer range"),
            Self::TrailingBytes => f.write_str("unexpected trailing bytes after decoded frame"),
        }
    }
}

impl std::error::Error for TelemetryCompressError {}

/// Lossless quantized telemetry sample for position, velocity, and battery state.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct QuantizedSample {
    pub timestamp_ms: u64,
    pub pos_mm: [i32; 3],
    pub vel_mms: [i32; 3],
    pub battery_mv: u16,
    pub battery_soc_bps: u16,
    pub battery_temp_deci_c: i16,
}
