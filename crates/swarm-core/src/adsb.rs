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
