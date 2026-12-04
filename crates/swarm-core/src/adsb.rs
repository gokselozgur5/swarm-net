//! ADS-B Mode-S DF17 frame parser and aircraft state tracker.

use std::collections::HashMap;

/// 24-bit ICAO aircraft address.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct IcaoAddress(pub u32);

/// Errors returned when decoding or validating an ADS-B frame.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum AdsbError {
    /// Frame length is not 14 bytes (112-bit extended squitter).
    InvalidLength(usize),
    /// Downlink Format is not DF17 (17).
    UnsupportedDf(u8),
    /// Mode-S CRC-24 parity check failed.
    BadCrc,
}

/// Decoded payload variants from a DF17 extended squitter frame.
#[derive(Debug, Clone, PartialEq)]
pub enum AdsbPayload {
    /// Aircraft identification (TC 1-4): 8-char trimmed callsign.
    Identification { callsign: String },
    /// Airborne position (TC 9-18): barometric altitude in feet.
    AirbornePosition { altitude_ft: i32 },
    /// Airborne velocity (TC 19): ground speed in knots and heading in degrees.
    AirborneVelocity { speed_kts: f64, heading_deg: f64 },
    /// Other or unsupported Type Code.
    Other { type_code: u8 },
}

/// Decoded DF17 ADS-B frame.
#[derive(Debug, Clone, PartialEq)]
pub struct AdsbFrame {
    pub icao: IcaoAddress,
    pub type_code: u8,
    pub payload: AdsbPayload,
}

/// Tracked state for a single aircraft.
#[derive(Debug, Clone, PartialEq)]
pub struct AircraftState {
    pub icao: IcaoAddress,
    pub callsign: Option<String>,
    pub altitude_ft: Option<i32>,
    pub speed_kts: Option<f64>,
    pub heading_deg: Option<f64>,
    pub last_seen_ms: u64,
}

const MODES_CRC24_POLY: u32 = 0xFFF409;
const CALLSIGN_CHARSET: &[u8; 64] =
    b"#ABCDEFGHIJKLMNOPQRSTUVWXYZ##### ###############0123456789######";

/// Compute Mode-S 24-bit CRC over the first 11 bytes (88 bits).
pub fn crc24(frame: &[u8]) -> u32 {
    let mut crc: u32 = 0;
    for &byte in &frame[..11] {
        crc ^= (byte as u32) << 16;
        for _ in 0..8 {
            crc = if (crc & 0x80_0000) != 0 {
                ((crc << 1) ^ MODES_CRC24_POLY) & 0xFF_FFFF
            } else {
                (crc << 1) & 0xFF_FFFF
            };
        }
    }
    crc
}

/// Decode a 14-byte (112-bit) Mode-S DF17 ADS-B frame.
pub fn decode_df17_frame(frame: &[u8]) -> Result<AdsbFrame, AdsbError> {
    if frame.len() != 14 {
        return Err(AdsbError::InvalidLength(frame.len()));
    }
    let df = frame[0] >> 3;
    if df != 17 {
        return Err(AdsbError::UnsupportedDf(df));
    }
    let expected_crc = ((frame[11] as u32) << 16) | ((frame[12] as u32) << 8) | (frame[13] as u32);
    if crc24(frame) != expected_crc {
        return Err(AdsbError::BadCrc);
    }
    let icao = IcaoAddress(((frame[1] as u32) << 16) | ((frame[2] as u32) << 8) | (frame[3] as u32));
    let tc = frame[4] >> 3;
    let payload = match tc {
        1..=4 => AdsbPayload::Identification { callsign: decode_callsign(&frame[5..11]) },
        9..=18 => AdsbPayload::AirbornePosition { altitude_ft: decode_altitude_ft(&frame[5..7]) },
        19 => decode_velocity(&frame[5..11]),
        _ => AdsbPayload::Other { type_code: tc },
    };
    Ok(AdsbFrame { icao, type_code: tc, payload })
}

fn decode_callsign(bytes: &[u8]) -> String {
    let mut chars = Vec::with_capacity(8);
    let bits: u64 = bytes.iter().fold(0u64, |acc, &b| (acc << 8) | (b as u64));
    for shift in (0..8).rev() {
        let idx = ((bits >> (shift * 6)) & 0x3F) as usize;
        chars.push(CALLSIGN_CHARSET[idx] as char);
    }
    chars.into_iter().collect::<String>().trim().to_string()
}

fn decode_altitude_ft(bytes: &[u8]) -> i32 {
    let raw = ((bytes[0] as u16) << 8) | (bytes[1] as u16);
    let q_bit = (raw & 0x0010) != 0;
    let n = (((raw & 0x0FE0) >> 1) | (raw & 0x000F)) as i32;
    if q_bit { n * 25 - 1000 } else { n * 100 - 1000 }
}

fn decode_velocity(bytes: &[u8]) -> AdsbPayload {
    let ew_sign = if (bytes[1] & 0x04) != 0 { -1.0 } else { 1.0 };
    let ew_vel = (((bytes[1] & 0x03) as u16) << 8 | (bytes[2] as u16)) as f64 - 1.0;
    let ns_sign = if (bytes[3] & 0x80) != 0 { -1.0 } else { 1.0 };
    let ns_vel = (((bytes[3] & 0x7F) as u16) << 3 | ((bytes[4] >> 5) as u16)) as f64 - 1.0;
    let vx = ew_sign * ew_vel.max(0.0);
    let vy = ns_sign * ns_vel.max(0.0);
    let speed_kts = (vx * vx + vy * vy).sqrt();
    let heading_deg = vx.atan2(vy).to_degrees().rem_euclid(360.0);
    AdsbPayload::AirborneVelocity { speed_kts, heading_deg }
}

/// Tracks active aircraft states from decoded ADS-B frames.
#[derive(Debug, Default)]
pub struct AdsbTracker {
    aircraft: HashMap<IcaoAddress, AircraftState>,
}

impl AdsbTracker {
    /// Create a new empty tracker.
    pub fn new() -> Self {
        Self::default()
    }

    /// Update or insert aircraft state from a decoded frame.
    pub fn update(&mut self, frame: &AdsbFrame, timestamp_ms: u64) {
        let entry = self.aircraft.entry(frame.icao).or_insert_with(|| AircraftState {
            icao: frame.icao,
            callsign: None,
            altitude_ft: None,
            speed_kts: None,
            heading_deg: None,
            last_seen_ms: timestamp_ms,
        });
        entry.last_seen_ms = timestamp_ms;
        match &frame.payload {
            AdsbPayload::Identification { callsign } => entry.callsign = Some(callsign.clone()),
            AdsbPayload::AirbornePosition { altitude_ft } => entry.altitude_ft = Some(*altitude_ft),
            AdsbPayload::AirborneVelocity { speed_kts, heading_deg } => {
                entry.speed_kts = Some(*speed_kts);
                entry.heading_deg = Some(*heading_deg);
            }
            AdsbPayload::Other { .. } => {}
        }
    }

    /// Return tracked state for an ICAO address.
    pub fn get(&self, icao: IcaoAddress) -> Option<&AircraftState> {
        self.aircraft.get(&icao)
    }

    /// Remove aircraft not seen within `max_age_ms` relative to `now_ms`.
    pub fn prune_stale(&mut self, now_ms: u64, max_age_ms: u64) -> usize {
        let before = self.aircraft.len();
        self.aircraft.retain(|_, s| now_ms.saturating_sub(s.last_seen_ms) <= max_age_ms);
        before - self.aircraft.len()
    }

    /// Number of currently tracked aircraft.
    pub fn len(&self) -> usize {
        self.aircraft.len()
    }

    /// Returns true if no aircraft are currently tracked.
    pub fn is_empty(&self) -> bool {
        self.aircraft.is_empty()
    }
}
