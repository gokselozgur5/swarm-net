//! Lossless delta-varint and ZigZag telemetry frame compressor.
//!
//! SWTR version 1 pairs the Rust producer with the Rust reader.
//! SWTP version 1 pairs the Python producer with the Python reader.
//! Legacy SWTC version 1 needs an explicit producer before either reader runs.

use std::fmt;

pub const FRAME_MAGIC: [u8; 4] = *b"SWTR";
const LEGACY_FRAME_MAGIC: [u8; 4] = *b"SWTC";
const PYTHON_FRAME_MAGIC: [u8; 4] = *b"SWTP";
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
    FormatMismatch,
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
            Self::FormatMismatch => f.write_str("format mismatch"),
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

/// Maps a signed 64-bit integer to unsigned using ZigZag encoding.
pub fn zigzag_encode(value: i64) -> u64 {
    ((value << 1) ^ (value >> 63)) as u64
}

/// Reverses ZigZag encoding back into a signed 64-bit integer.
pub fn zigzag_decode(encoded: u64) -> i64 {
    ((encoded >> 1) as i64) ^ (-((encoded & 1) as i64))
}

/// Appends an unsigned 64-bit integer using LEB128 varint encoding.
pub fn encode_varint(mut value: u64, out: &mut Vec<u8>) {
    loop {
        let low = (value & 0x7f) as u8;
        value >>= 7;
        if value == 0 {
            out.push(low);
            break;
        }
        out.push(low | 0x80);
    }
}

/// Reads an unsigned LEB128 varint starting at `cursor`.
pub fn decode_varint(bytes: &[u8], cursor: &mut usize) -> Result<u64, TelemetryCompressError> {
    let mut result = 0u64;
    let mut shift = 0u32;
    while let Some(&byte) = bytes.get(*cursor) {
        *cursor += 1;
        if shift == 63 && byte > 1 {
            return Err(TelemetryCompressError::VarintOverflow);
        }
        result |= u64::from(byte & 0x7f) << shift;
        if byte & 0x80 == 0 {
            return Ok(result);
        }
        shift += 7;
    }
    Err(TelemetryCompressError::TruncatedFrame)
}

fn encode_signed_varint(value: i64, out: &mut Vec<u8>) {
    encode_varint(zigzag_encode(value), out);
}

fn decode_signed_varint(bytes: &[u8], cursor: &mut usize) -> Result<i64, TelemetryCompressError> {
    Ok(zigzag_decode(decode_varint(bytes, cursor)?))
}

/// Compresses a non-empty slice of quantized telemetry samples losslessly.
pub fn compress_samples(samples: &[QuantizedSample]) -> Result<Vec<u8>, TelemetryCompressError> {
    let Some(first) = samples.first() else {
        return Err(TelemetryCompressError::EmptyInput);
    };
    let mut out = Vec::with_capacity(6 + samples.len() * 12);
    out.extend_from_slice(&FRAME_MAGIC);
    out.push(FRAME_VERSION);
    encode_varint(samples.len() as u64, &mut out);

    encode_varint(first.timestamp_ms, &mut out);
    for v in first.pos_mm {
        encode_signed_varint(i64::from(v), &mut out);
    }
    for v in first.vel_mms {
        encode_signed_varint(i64::from(v), &mut out);
    }
    encode_varint(u64::from(first.battery_mv), &mut out);
    encode_varint(u64::from(first.battery_soc_bps), &mut out);
    encode_signed_varint(i64::from(first.battery_temp_deci_c), &mut out);

    for pair in samples.windows(2) {
        let (prev, curr) = (&pair[0], &pair[1]);
        let dt = i64::try_from(curr.timestamp_ms as i128 - prev.timestamp_ms as i128)
            .map_err(|_| TelemetryCompressError::NumericOverflow)?;
        encode_signed_varint(dt, &mut out);
        for i in 0..3 {
            encode_signed_varint(
                i64::from(curr.pos_mm[i]) - i64::from(prev.pos_mm[i]),
                &mut out,
            );
        }
        for i in 0..3 {
            encode_signed_varint(
                i64::from(curr.vel_mms[i]) - i64::from(prev.vel_mms[i]),
                &mut out,
            );
        }
        encode_signed_varint(
            i64::from(curr.battery_mv) - i64::from(prev.battery_mv),
            &mut out,
        );
        encode_signed_varint(
            i64::from(curr.battery_soc_bps) - i64::from(prev.battery_soc_bps),
            &mut out,
        );
        encode_signed_varint(
            i64::from(curr.battery_temp_deci_c) - i64::from(prev.battery_temp_deci_c),
            &mut out,
        );
    }
    Ok(out)
}

fn decode_header(bytes: &[u8]) -> Result<(usize, usize), TelemetryCompressError> {
    if bytes.len() < 5 {
        return Err(TelemetryCompressError::TruncatedFrame);
    }
    let magic = &bytes[..4];
    if magic == PYTHON_FRAME_MAGIC {
        return Err(TelemetryCompressError::FormatMismatch);
    }
    if magic != FRAME_MAGIC && magic != LEGACY_FRAME_MAGIC {
        return Err(TelemetryCompressError::InvalidHeader);
    }
    if bytes[4] != FRAME_VERSION {
        return Err(TelemetryCompressError::UnsupportedVersion(bytes[4]));
    }
    let mut cursor = 5;
    let count = decode_varint(bytes, &mut cursor)?;
    if count == 0 {
        return Err(TelemetryCompressError::EmptyInput);
    }
    let count = usize::try_from(count).map_err(|_| TelemetryCompressError::NumericOverflow)?;
    Ok((count, cursor))
}

fn decode_anchor(
    bytes: &[u8],
    cursor: &mut usize,
) -> Result<QuantizedSample, TelemetryCompressError> {
    let timestamp_ms = decode_varint(bytes, cursor)?;
    let mut pos_mm = [0i32; 3];
    for slot in &mut pos_mm {
        *slot = i32::try_from(decode_signed_varint(bytes, cursor)?)
            .map_err(|_| TelemetryCompressError::NumericOverflow)?;
    }
    let mut vel_mms = [0i32; 3];
    for slot in &mut vel_mms {
        *slot = i32::try_from(decode_signed_varint(bytes, cursor)?)
            .map_err(|_| TelemetryCompressError::NumericOverflow)?;
    }
    let battery_mv = u16::try_from(decode_varint(bytes, cursor)?)
        .map_err(|_| TelemetryCompressError::NumericOverflow)?;
    let battery_soc_bps = u16::try_from(decode_varint(bytes, cursor)?)
        .map_err(|_| TelemetryCompressError::NumericOverflow)?;
    let battery_temp_deci_c = i16::try_from(decode_signed_varint(bytes, cursor)?)
        .map_err(|_| TelemetryCompressError::NumericOverflow)?;
    Ok(QuantizedSample {
        timestamp_ms,
        pos_mm,
        vel_mms,
        battery_mv,
        battery_soc_bps,
        battery_temp_deci_c,
    })
}

fn add_delta<T: TryFrom<i64>>(
    base: i64,
    bytes: &[u8],
    cursor: &mut usize,
) -> Result<T, TelemetryCompressError> {
    let delta = decode_signed_varint(bytes, cursor)?;
    base.checked_add(delta)
        .and_then(|v| T::try_from(v).ok())
        .ok_or(TelemetryCompressError::NumericOverflow)
}

/// Imports an archive. Legacy SWTC requires producer `rust` and does not decode first.
pub fn import_samples(
    bytes: &[u8],
    producer: Option<&str>,
) -> Result<Vec<QuantizedSample>, TelemetryCompressError> {
    if bytes.len() < 5 {
        return Err(TelemetryCompressError::TruncatedFrame);
    }
    let magic = &bytes[..4];
    let foreign = magic == PYTHON_FRAME_MAGIC || producer == Some("python");
    if foreign || (magic == LEGACY_FRAME_MAGIC && producer != Some("rust")) {
        return Err(TelemetryCompressError::FormatMismatch);
    }
    decompress_samples(bytes)
}

/// Decompresses a telemetry frame back into exact quantized samples.
pub fn decompress_samples(bytes: &[u8]) -> Result<Vec<QuantizedSample>, TelemetryCompressError> {
    let (count, mut cursor) = decode_header(bytes)?;
    let mut out = Vec::with_capacity(count.min(4096));
    let mut prev = decode_anchor(bytes, &mut cursor)?;
    out.push(prev);

    for _ in 1..count {
        let dt = decode_signed_varint(bytes, &mut cursor)?;
        let ts = i128::from(prev.timestamp_ms) + i128::from(dt);
        let timestamp_ms =
            u64::try_from(ts).map_err(|_| TelemetryCompressError::NumericOverflow)?;
        let mut pos_mm = [0i32; 3];
        for (i, slot) in pos_mm.iter_mut().enumerate() {
            *slot = add_delta(i64::from(prev.pos_mm[i]), bytes, &mut cursor)?;
        }
        let mut vel_mms = [0i32; 3];
        for (i, slot) in vel_mms.iter_mut().enumerate() {
            *slot = add_delta(i64::from(prev.vel_mms[i]), bytes, &mut cursor)?;
        }
        prev = QuantizedSample {
            timestamp_ms,
            pos_mm,
            vel_mms,
            battery_mv: add_delta(i64::from(prev.battery_mv), bytes, &mut cursor)?,
            battery_soc_bps: add_delta(i64::from(prev.battery_soc_bps), bytes, &mut cursor)?,
            battery_temp_deci_c: add_delta(
                i64::from(prev.battery_temp_deci_c),
                bytes,
                &mut cursor,
            )?,
        };
        out.push(prev);
    }
    if cursor != bytes.len() {
        return Err(TelemetryCompressError::TrailingBytes);
    }
    Ok(out)
}

pub const RAW_SAMPLE_BYTES: usize = 38;

/// Compression ratio and size summary for a telemetry frame.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CompressionStats {
    pub sample_count: usize,
    pub raw_bytes: usize,
    pub compressed_bytes: usize,
    pub ratio: f64,
}

/// Computes raw versus compressed byte statistics for a frame.
pub fn compression_stats(samples: &[QuantizedSample], encoded: &[u8]) -> CompressionStats {
    let raw_bytes = samples.len() * RAW_SAMPLE_BYTES;
    let compressed_bytes = encoded.len();
    let ratio = if compressed_bytes == 0 {
        0.0
    } else {
        raw_bytes as f64 / compressed_bytes as f64
    };
    CompressionStats {
        sample_count: samples.len(),
        raw_bytes,
        compressed_bytes,
        ratio,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample(ts: u64, x: i32, vx: i32, mv: u16, soc: u16, temp: i16) -> QuantizedSample {
        QuantizedSample {
            timestamp_ms: ts,
            pos_mm: [x, x / 2, -x / 4],
            vel_mms: [vx, -vx / 2, 120],
            battery_mv: mv,
            battery_soc_bps: soc,
            battery_temp_deci_c: temp,
        }
    }

    #[test]
    fn zigzag_and_varint_round_trip_extremes() {
        for v in [0i64, -1, 1, -2, 2, -100_000, i64::MIN, i64::MAX] {
            assert_eq!(zigzag_decode(zigzag_encode(v)), v);
        }
        for u in [0u64, 1, 127, 128, 16_383, 16_384, u64::MAX] {
            let mut buf = Vec::new();
            encode_varint(u, &mut buf);
            let mut cur = 0;
            assert_eq!(decode_varint(&buf, &mut cur), Ok(u));
            assert_eq!(cur, buf.len());
        }
    }

    #[test]
    fn round_trip_flight_trace_is_lossless_and_compact() {
        let trace: Vec<QuantizedSample> = (0..20)
            .map(|i| {
                sample(
                    1_700_000_000_000 + i * 100,
                    10_000 + (i as i32) * 150,
                    1500,
                    22_800 - (i as u16) * 5,
                    9_500 - (i as u16) * 4,
                    245,
                )
            })
            .collect();
        let encoded = compress_samples(&trace).expect("compress should succeed");
        let decoded = decompress_samples(&encoded).expect("decompress should succeed");
        assert_eq!(decoded, trace);
        let stats = compression_stats(&trace, &encoded);
        assert_eq!(stats.sample_count, 20);
        assert!(stats.ratio > 2.0, "expected >2x ratio, got {}", stats.ratio);
    }

    #[test]
    fn handles_single_sample_and_extreme_signed_jumps() {
        let single = vec![sample(500, -42, 0, 14_800, 10_000, -250)];
        let enc_single = compress_samples(&single).unwrap();
        assert_eq!(decompress_samples(&enc_single).unwrap(), single);

        let extreme = vec![
            QuantizedSample {
                timestamp_ms: 10_000,
                pos_mm: [i32::MIN, 0, i32::MAX],
                vel_mms: [i32::MAX, -500, i32::MIN],
                battery_mv: 0,
                battery_soc_bps: 0,
                battery_temp_deci_c: i16::MIN,
            },
            QuantizedSample {
                timestamp_ms: 9_500,
                pos_mm: [i32::MAX, -1, i32::MIN],
                vel_mms: [i32::MIN, 500, i32::MAX],
                battery_mv: u16::MAX,
                battery_soc_bps: 10_000,
                battery_temp_deci_c: i16::MAX,
            },
        ];
        let enc = compress_samples(&extreme).unwrap();
        assert_eq!(decompress_samples(&enc).unwrap(), extreme);
    }

    #[test]
    fn rejects_empty_and_malformed_frames() {
        assert_eq!(
            compress_samples(&[]),
            Err(TelemetryCompressError::EmptyInput)
        );
        assert_eq!(
            decompress_samples(b"SWT"),
            Err(TelemetryCompressError::TruncatedFrame)
        );
        assert_eq!(
            decompress_samples(b"BAD!1\x01"),
            Err(TelemetryCompressError::InvalidHeader)
        );
        assert_eq!(
            decompress_samples(b"SWTC\x02\x01"),
            Err(TelemetryCompressError::UnsupportedVersion(2))
        );
        let mut enc = compress_samples(&[sample(1, 2, 3, 4, 5, 6)]).unwrap();
        enc.push(0x99);
        assert_eq!(
            decompress_samples(&enc),
            Err(TelemetryCompressError::TrailingBytes)
        );
        let overflow = [0x80u8; 9].into_iter().chain([0x02]).collect::<Vec<u8>>();
        assert_eq!(
            decode_varint(&overflow, &mut 0),
            Err(TelemetryCompressError::VarintOverflow)
        );
    }

    #[test]
    fn archive_ids_reject_ambiguous_swtc_before_payload() {
        let legacy = b"SWTC\x01\x01\x01\x00\x00\x00\x00\x00\x00\x00\x00\x00";
        let decoded = import_samples(legacy, Some("rust")).unwrap();
        assert_eq!(decoded.len(), 1);
        assert_eq!(decompress_samples(legacy).unwrap(), decoded);
        let ambiguous = b"SWTC\x01\xff\xff\xff\xff";
        assert_eq!(
            import_samples(ambiguous, None),
            Err(TelemetryCompressError::FormatMismatch)
        );
        let python = b"SWTP\x01\xff\xff\xff\xff";
        assert_eq!(
            import_samples(python, Some("rust")),
            Err(TelemetryCompressError::FormatMismatch)
        );
        let fresh = compress_samples(&[sample(1, 0, 0, 0, 0, 0)]).unwrap();
        assert_eq!(&fresh[..4], b"SWTR");
    }
}
