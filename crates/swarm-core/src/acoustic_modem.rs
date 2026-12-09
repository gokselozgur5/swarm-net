//! Acoustic FSK packet framing with preamble, sync word, CRC-16, and Doppler guards.

use std::fmt;

pub const PREAMBLE_BYTE: u8 = 0xAA;
pub const DEFAULT_SYNC_WORD: u16 = 0x2DD5;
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
            Self::LengthMismatch {
                declared,
                available,
            } => write!(f, "len {declared} != {available}"),
            Self::CrcMismatch { expected, actual } => {
                write!(f, "crc 0x{expected:04x} != 0x{actual:04x}")
            }
            Self::DopplerLimitExceeded { shift_hz, max_hz } => {
                write!(f, "doppler {shift_hz:.2} > {max_hz:.2} Hz")
            }
            Self::SymbolDurationTooShort { duration_s, min_s } => {
                write!(f, "symbol {duration_s:.6} < {min_s:.6} s")
            }
            Self::InsufficientToneSeparation {
                spacing_hz,
                required_hz,
            } => {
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
            speed_of_sound_mps: 343.0,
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
        return Err(AcousticModemError::InvalidConfig(
            "carrier_hz must be positive",
        ));
    }
    if !speed_of_sound_mps.is_finite() || speed_of_sound_mps <= 0.0 {
        return Err(AcousticModemError::InvalidConfig(
            "speed_of_sound_mps must be positive",
        ));
    }
    if !relative_speed_mps.is_finite() || relative_speed_mps.abs() >= speed_of_sound_mps {
        return Err(AcousticModemError::InvalidConfig(
            "relative speed must be subsonic",
        ));
    }
    Ok(carrier_hz * (relative_speed_mps / speed_of_sound_mps))
}

/// Validated acoustic FSK link metrics under a relative velocity.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ModemLinkMetrics {
    pub shifted_f0_hz: f64,
    pub shifted_f1_hz: f64,
    pub doppler_shift_hz: f64,
    pub symbol_rate_baud: f64,
    pub tone_spacing_hz: f64,
}

fn validate_config(cfg: &AcousticModemConfig) -> Result<(), AcousticModemError> {
    let freqs_ok =
        cfg.f0_hz.is_finite() && cfg.f1_hz.is_finite() && cfg.f0_hz > 0.0 && cfg.f1_hz > 0.0;
    let timing_ok = cfg.symbol_duration_s.is_finite()
        && cfg.symbol_duration_s > 0.0
        && cfg.min_symbol_duration_s.is_finite()
        && cfg.min_symbol_duration_s > 0.0;
    let doppler_ok = cfg.max_doppler_hz.is_finite()
        && cfg.max_doppler_hz >= 0.0
        && cfg.min_tone_spacing_hz.is_finite()
        && cfg.min_tone_spacing_hz > 0.0;
    if !freqs_ok
        || !timing_ok
        || !doppler_ok
        || !cfg.speed_of_sound_mps.is_finite()
        || cfg.speed_of_sound_mps <= 0.0
    {
        return Err(AcousticModemError::InvalidConfig(
            "non-finite or non-positive parameter",
        ));
    }
    if cfg.preamble_len < 2 || cfg.max_payload_len == 0 || cfg.max_payload_len > MAX_PAYLOAD_LEN {
        return Err(AcousticModemError::InvalidConfig(
            "invalid preamble_len or max_payload_len",
        ));
    }
    Ok(())
}

/// Guards symbol duration, Doppler shift bounds, and FSK tone orthogonality.
pub fn guard_symbol_and_tones(
    cfg: &AcousticModemConfig,
    relative_speed_mps: f64,
) -> Result<ModemLinkMetrics, AcousticModemError> {
    validate_config(cfg)?;
    if cfg.symbol_duration_s < cfg.min_symbol_duration_s {
        return Err(AcousticModemError::SymbolDurationTooShort {
            duration_s: cfg.symbol_duration_s,
            min_s: cfg.min_symbol_duration_s,
        });
    }
    let df0 = doppler_shift_hz(cfg.f0_hz, relative_speed_mps, cfg.speed_of_sound_mps)?;
    let df1 = doppler_shift_hz(cfg.f1_hz, relative_speed_mps, cfg.speed_of_sound_mps)?;
    let peak_shift = df0.abs().max(df1.abs());
    if peak_shift > cfg.max_doppler_hz {
        return Err(AcousticModemError::DopplerLimitExceeded {
            shift_hz: peak_shift,
            max_hz: cfg.max_doppler_hz,
        });
    }
    let shifted_f0_hz = cfg.f0_hz + df0;
    let shifted_f1_hz = cfg.f1_hz + df1;
    let tone_spacing_hz = (shifted_f1_hz - shifted_f0_hz).abs();
    let required_hz = cfg
        .min_tone_spacing_hz
        .max((1.0 / cfg.symbol_duration_s) + 2.0 * peak_shift);
    if tone_spacing_hz < required_hz {
        return Err(AcousticModemError::InsufficientToneSeparation {
            spacing_hz: tone_spacing_hz,
            required_hz,
        });
    }
    let signed_peak = if df0.abs() >= df1.abs() { df0 } else { df1 };
    Ok(ModemLinkMetrics {
        shifted_f0_hz,
        shifted_f1_hz,
        doppler_shift_hz: signed_peak,
        symbol_rate_baud: 1.0 / cfg.symbol_duration_s,
        tone_spacing_hz,
    })
}

/// Acoustic FSK packet framer and link guard codec.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AcousticModem {
    config: AcousticModemConfig,
}

impl AcousticModem {
    /// Creates an acoustic modem after verifying baseline timing and tone spacing.
    pub fn new(config: AcousticModemConfig) -> Result<Self, AcousticModemError> {
        guard_symbol_and_tones(&config, 0.0)?;
        Ok(Self { config })
    }

    /// Returns the active modem configuration.
    pub fn config(&self) -> &AcousticModemConfig {
        &self.config
    }

    /// Encodes a packet into `[preamble][sync_word][header][payload][crc16]`.
    pub fn encode_packet(&self, packet: &AcousticPacket) -> Result<Vec<u8>, AcousticModemError> {
        let len = packet.payload.len();
        if len == 0 {
            return Err(AcousticModemError::EmptyPayload);
        }
        if len > self.config.max_payload_len {
            return Err(AcousticModemError::PayloadTooLarge {
                len,
                max: self.config.max_payload_len,
            });
        }
        let mut frame = Vec::with_capacity(self.config.preamble_len + 8 + len);
        frame.resize(self.config.preamble_len, PREAMBLE_BYTE);
        frame.extend_from_slice(&self.config.sync_word.to_be_bytes());
        let body_start = frame.len();
        frame.extend_from_slice(&[packet.src_id, packet.dst_id, packet.seq, len as u8]);
        frame.extend_from_slice(&packet.payload);
        let crc = crc16_ccitt(&frame[body_start..]);
        frame.extend_from_slice(&crc.to_be_bytes());
        Ok(frame)
    }

    fn find_sync_offset(&self, rx_bytes: &[u8]) -> Option<usize> {
        let sync = self.config.sync_word.to_be_bytes();
        rx_bytes
            .windows(4)
            .position(|w| {
                w[0] == PREAMBLE_BYTE && w[1] == PREAMBLE_BYTE && w[2] == sync[0] && w[3] == sync[1]
            })
            .map(|idx| idx + 4)
    }

    /// Locates preamble + sync word, verifies length and CRC-16, and decodes the packet.
    pub fn decode_packet(&self, rx_bytes: &[u8]) -> Result<AcousticPacket, AcousticModemError> {
        let body_start = self
            .find_sync_offset(rx_bytes)
            .ok_or(AcousticModemError::SyncWordNotFound)?;
        let rest = &rx_bytes[body_start..];
        if rest.len() < 7 {
            return Err(AcousticModemError::TruncatedFrame);
        }
        let len = usize::from(rest[3]);
        if len == 0 {
            return Err(AcousticModemError::EmptyPayload);
        }
        if len > self.config.max_payload_len {
            return Err(AcousticModemError::PayloadTooLarge {
                len,
                max: self.config.max_payload_len,
            });
        }
        if rest.len() < 4 + len + 2 {
            return Err(AcousticModemError::LengthMismatch {
                declared: len,
                available: rest.len().saturating_sub(6),
            });
        }
        let expected = u16::from_be_bytes([rest[4 + len], rest[5 + len]]);
        let actual = crc16_ccitt(&rest[..4 + len]);
        if actual != expected {
            return Err(AcousticModemError::CrcMismatch { expected, actual });
        }
        Ok(AcousticPacket {
            src_id: rest[0],
            dst_id: rest[1],
            seq: rest[2],
            payload: rest[4..4 + len].to_vec(),
        })
    }

    /// Maps frame bytes (MSB-first) to Doppler-shifted FSK tones after link validation.
    pub fn modulate_fsk_tones(
        &self,
        frame: &[u8],
        relative_speed_mps: f64,
    ) -> Result<Vec<f64>, AcousticModemError> {
        if frame.is_empty() {
            return Err(AcousticModemError::EmptyPayload);
        }
        let link = guard_symbol_and_tones(&self.config, relative_speed_mps)?;
        let mut tones = Vec::with_capacity(frame.len() * 8);
        for &byte in frame {
            for shift in (0..8).rev() {
                let bit = (byte >> shift) & 1;
                tones.push(if bit == 1 {
                    link.shifted_f1_hz
                } else {
                    link.shifted_f0_hz
                });
            }
        }
        Ok(tones)
    }

    /// Demodulates FSK symbol tones back into frame bytes using Doppler-compensated tones.
    pub fn demodulate_fsk_tones(
        &self,
        tones_hz: &[f64],
        relative_speed_mps: f64,
    ) -> Result<Vec<u8>, AcousticModemError> {
        if tones_hz.is_empty() || tones_hz.len() % 8 != 0 {
            return Err(AcousticModemError::InvalidSampleCount(tones_hz.len()));
        }
        let link = guard_symbol_and_tones(&self.config, relative_speed_mps)?;
        let mut out = Vec::with_capacity(tones_hz.len() / 8);
        for chunk in tones_hz.chunks_exact(8) {
            let mut byte = 0u8;
            for &tone in chunk {
                if !tone.is_finite() {
                    return Err(AcousticModemError::InvalidConfig("non-finite tone sample"));
                }
                let bit =
                    u8::from((tone - link.shifted_f1_hz).abs() < (tone - link.shifted_f0_hz).abs());
                byte = (byte << 1) | bit;
            }
            out.push(byte);
        }
        Ok(out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn crc16_matches_ccitt_false_standard_vector() {
        assert_eq!(crc16_ccitt(b"123456789"), 0x29B1);
        assert_eq!(crc16_ccitt(&[]), 0xFFFF);
    }

    #[test]
    fn encode_decode_round_trip_with_leading_noise() {
        let modem = AcousticModem::new(AcousticModemConfig::default()).unwrap();
        let pkt = AcousticPacket {
            src_id: 3,
            dst_id: 17,
            seq: 42,
            payload: b"DIVE-OK".to_vec(),
        };
        let frame = modem.encode_packet(&pkt).unwrap();
        let mut rx = vec![0x00, 0x55, 0xFF];
        rx.extend_from_slice(&frame);
        assert_eq!(modem.decode_packet(&rx).unwrap(), pkt);
    }

    #[test]
    fn framing_rejects_crc_corruption_missing_sync_and_bad_lengths() {
        let modem = AcousticModem::new(AcousticModemConfig::default()).unwrap();
        let pkt = AcousticPacket {
            src_id: 1,
            dst_id: 2,
            seq: 9,
            payload: vec![0xAB, 0xCD],
        };
        let mut frame = modem.encode_packet(&pkt).unwrap();
        let last = frame.len() - 1;
        frame[last] ^= 0x01;
        assert!(matches!(
            modem.decode_packet(&frame),
            Err(AcousticModemError::CrcMismatch { .. })
        ));
        assert_eq!(
            modem.decode_packet(&[0x11, 0x22, 0x33, 0x44]),
            Err(AcousticModemError::SyncWordNotFound)
        );
        assert_eq!(
            modem.decode_packet(&frame[..8]),
            Err(AcousticModemError::TruncatedFrame)
        );
        let empty = AcousticPacket {
            src_id: 1,
            dst_id: 2,
            seq: 0,
            payload: Vec::new(),
        };
        assert_eq!(
            modem.encode_packet(&empty),
            Err(AcousticModemError::EmptyPayload)
        );
        let oversized = AcousticPacket {
            src_id: 1,
            dst_id: 2,
            seq: 0,
            payload: vec![1; 256],
        };
        assert!(matches!(
            modem.encode_packet(&oversized),
            Err(AcousticModemError::PayloadTooLarge { .. })
        ));
    }

    #[test]
    fn doppler_shift_and_link_metrics_track_relative_velocity() {
        let cfg = AcousticModemConfig::default();
        let closing = guard_symbol_and_tones(&cfg, 2.0).unwrap();
        let expected_df0 = 12_000.0 * 2.0 / 343.0;
        let expected_df1 = 14_000.0 * 2.0 / 343.0;
        assert!((closing.shifted_f0_hz - (12_000.0 + expected_df0)).abs() < 1e-9);
        assert!((closing.shifted_f1_hz - (14_000.0 + expected_df1)).abs() < 1e-9);
        assert!((closing.doppler_shift_hz - expected_df1).abs() < 1e-9);
        assert!((closing.symbol_rate_baud - 100.0).abs() < 1e-9);
        let receding = guard_symbol_and_tones(&cfg, -2.0).unwrap();
        assert!((receding.doppler_shift_hz + expected_df1).abs() < 1e-9);
    }

    #[test]
    fn guards_reject_excess_doppler_short_symbols_and_narrow_spacing() {
        let cfg = AcousticModemConfig::default();
        assert!(matches!(
            guard_symbol_and_tones(&cfg, 20.0),
            Err(AcousticModemError::DopplerLimitExceeded { .. })
        ));
        let short_sym = AcousticModemConfig {
            symbol_duration_s: 0.001,
            ..cfg
        };
        assert!(matches!(
            guard_symbol_and_tones(&short_sym, 0.0),
            Err(AcousticModemError::SymbolDurationTooShort { .. })
        ));
        let narrow = AcousticModemConfig {
            f1_hz: 12_150.0,
            ..cfg
        };
        assert!(matches!(
            guard_symbol_and_tones(&narrow, 0.0),
            Err(AcousticModemError::InsufficientToneSeparation { .. })
        ));
    }

    #[test]
    fn fsk_tone_round_trip_recovers_packet_under_doppler() {
        let modem = AcousticModem::new(AcousticModemConfig::default()).unwrap();
        let pkt = AcousticPacket {
            src_id: 7,
            dst_id: 12,
            seq: 99,
            payload: b"SWARM-SYNC".to_vec(),
        };
        let frame = modem.encode_packet(&pkt).unwrap();
        let mut tones = modem.modulate_fsk_tones(&frame, 2.0).unwrap();
        for (i, tone) in tones.iter_mut().enumerate() {
            *tone += if i % 2 == 0 { 25.0 } else { -25.0 };
        }
        let rx_bytes = modem.demodulate_fsk_tones(&tones, 2.0).unwrap();
        assert_eq!(modem.decode_packet(&rx_bytes).unwrap(), pkt);
        assert!(matches!(
            modem.demodulate_fsk_tones(&tones[..5], 2.0),
            Err(AcousticModemError::InvalidSampleCount(5))
        ));
    }

    #[test]
    fn default_in_air_speed_of_sound_rejects_10_mps_doppler() {
        let cfg = AcousticModemConfig::default();
        assert!((cfg.speed_of_sound_mps - 343.0).abs() < 1e-9);
        let err = guard_symbol_and_tones(&cfg, 10.0).unwrap_err();
        match err {
            AcousticModemError::DopplerLimitExceeded { shift_hz, max_hz } => {
                let expected_shift = 14_000.0 * 10.0 / 343.0;
                assert!((shift_hz - expected_shift).abs() < 1e-6);
                assert!((max_hz - 120.0).abs() < 1e-9);
            }
            other => panic!("expected DopplerLimitExceeded, got {other:?}"),
        }
    }

    #[test]
    fn rejects_python_frame_with_sync_word_not_found() {
        let modem = AcousticModem::new(AcousticModemConfig::default()).unwrap();
        // Python build_frame(b"HELLO", seq=7) with Python sync word 0x2DD4.
        let py_frame: [u8; 13] = [
            0xaa, 0xaa, 0x2d, 0xd4, 0x07, 0x05, 0x48, 0x45, 0x4c, 0x4c, 0x4f, 0xf3, 0x51,
        ];
        assert_eq!(
            modem.decode_packet(&py_frame),
            Err(AcousticModemError::SyncWordNotFound)
        );
    }
}
