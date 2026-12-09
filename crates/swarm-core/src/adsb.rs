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
    /// Airborne position (TC 9-18): barometric altitude in feet, if available.
    AirbornePosition { altitude_ft: Option<i32> },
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
    let icao =
        IcaoAddress(((frame[1] as u32) << 16) | ((frame[2] as u32) << 8) | (frame[3] as u32));
    let tc = frame[4] >> 3;
    let payload = match tc {
        1..=4 => AdsbPayload::Identification {
            callsign: decode_callsign(&frame[5..11]),
        },
        9..=18 => AdsbPayload::AirbornePosition {
            altitude_ft: decode_altitude_ft(&frame[5..7]),
        },
        19 => decode_velocity(&frame[4..11]),
        _ => AdsbPayload::Other { type_code: tc },
    };
    Ok(AdsbFrame {
        icao,
        type_code: tc,
        payload,
    })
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

fn decode_altitude_ft(bytes: &[u8]) -> Option<i32> {
    let alt12 = ((bytes[0] as u16) << 4) | ((bytes[1] as u16) >> 4);
    if alt12 == 0 || (alt12 & 0x010) == 0 {
        return None;
    }
    let n = (((alt12 & 0xFE0) >> 1) | (alt12 & 0x00F)) as i32;
    Some(n * 25 - 1000)
}

fn decode_velocity(bytes: &[u8]) -> AdsbPayload {
    let subtype = bytes[0] & 0x07;
    let scale = match subtype {
        1 | 3 => 1.0,
        2 | 4 => 4.0,
        _ => return AdsbPayload::Other { type_code: 19 },
    };
    match subtype {
        1 | 2 => {
            let ew_raw = (((bytes[1] & 0x03) as u16) << 8) | (bytes[2] as u16);
            let ns_raw = (((bytes[3] & 0x7F) as u16) << 3) | ((bytes[4] >> 5) as u16);
            if ew_raw == 0 || ns_raw == 0 {
                return AdsbPayload::Other { type_code: 19 };
            }
            let ew_sign = if (bytes[1] & 0x04) != 0 { -1.0 } else { 1.0 };
            let ns_sign = if (bytes[3] & 0x80) != 0 { -1.0 } else { 1.0 };
            let vx = ew_sign * ((ew_raw - 1) as f64) * scale;
            let vy = ns_sign * ((ns_raw - 1) as f64) * scale;
            AdsbPayload::AirborneVelocity {
                speed_kts: (vx * vx + vy * vy).sqrt(),
                heading_deg: vx.atan2(vy).to_degrees().rem_euclid(360.0),
            }
        }
        3 | 4 => {
            let hdg_avail = (bytes[1] & 0x04) != 0;
            let as_raw = (((bytes[3] & 0x7F) as u16) << 3) | ((bytes[4] >> 5) as u16);
            if !hdg_avail || as_raw == 0 {
                return AdsbPayload::Other { type_code: 19 };
            }
            let hdg_raw = (((bytes[1] & 0x03) as u16) << 8) | (bytes[2] as u16);
            AdsbPayload::AirborneVelocity {
                speed_kts: ((as_raw - 1) as f64) * scale,
                heading_deg: (hdg_raw as f64) * 360.0 / 1024.0,
            }
        }
        _ => unreachable!(),
    }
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
        let entry = self
            .aircraft
            .entry(frame.icao)
            .or_insert_with(|| AircraftState {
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
            AdsbPayload::AirbornePosition { altitude_ft } => {
                if let Some(alt) = altitude_ft {
                    entry.altitude_ft = Some(*alt);
                }
            }
            AdsbPayload::AirborneVelocity {
                speed_kts,
                heading_deg,
            } => {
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
        self.aircraft
            .retain(|_, s| now_ms.saturating_sub(s.last_seen_ms) <= max_age_ms);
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

#[cfg(test)]
mod tests {
    use super::*;

    fn build_df17(icao: u32, me: [u8; 7]) -> [u8; 14] {
        let mut frame = [0u8; 14];
        frame[0] = (17 << 3) | 5;
        frame[1] = ((icao >> 16) & 0xFF) as u8;
        frame[2] = ((icao >> 8) & 0xFF) as u8;
        frame[3] = (icao & 0xFF) as u8;
        frame[4..11].copy_from_slice(&me);
        let crc = crc24(&frame);
        frame[11] = ((crc >> 16) & 0xFF) as u8;
        frame[12] = ((crc >> 8) & 0xFF) as u8;
        frame[13] = (crc & 0xFF) as u8;
        frame
    }

    #[test]
    fn decode_rejects_invalid_length_df_and_crc() {
        assert_eq!(
            decode_df17_frame(&[0u8; 7]),
            Err(AdsbError::InvalidLength(7))
        );
        let mut bad_df = build_df17(0x4CA123, [0x20, 0, 0, 0, 0, 0, 0]);
        bad_df[0] = 11 << 3;
        assert_eq!(
            decode_df17_frame(&bad_df),
            Err(AdsbError::UnsupportedDf(11))
        );
        let mut bad_crc = build_df17(0x4CA123, [0x20, 0, 0, 0, 0, 0, 0]);
        bad_crc[13] ^= 0x01;
        assert_eq!(decode_df17_frame(&bad_crc), Err(AdsbError::BadCrc));
    }

    #[test]
    fn decode_identification_altitude_and_velocity() {
        let mut id_me = [0u8; 7];
        id_me[0] = 4 << 3;
        // "A1      " -> indices: A=1, 1=49, space=32
        let packed: u64 = (1 << 42)
            | (49 << 36)
            | (32 << 30)
            | (32 << 24)
            | (32 << 18)
            | (32 << 12)
            | (32 << 6)
            | 32;
        id_me[1..7].copy_from_slice(&packed.to_be_bytes()[2..8]);
        let id_frame = decode_df17_frame(&build_df17(0xABCDEF, id_me)).unwrap();
        assert_eq!(id_frame.icao, IcaoAddress(0xABCDEF));
        assert_eq!(
            id_frame.payload,
            AdsbPayload::Identification {
                callsign: "A1".into()
            }
        );

        let alt_me = [11 << 3, 0x05, 0x10, 0, 0, 0, 0];
        let alt_frame = decode_df17_frame(&build_df17(0xABCDEF, alt_me)).unwrap();
        assert_eq!(
            alt_frame.payload,
            AdsbPayload::AirbornePosition {
                altitude_ft: Some(-175)
            }
        );

        let vel_me = [19 << 3 | 1, 0, 101, 0, 0x20, 0, 0];
        let vel_frame = decode_df17_frame(&build_df17(0xABCDEF, vel_me)).unwrap();
        assert!(
            matches!(vel_frame.payload, AdsbPayload::AirborneVelocity { speed_kts, .. } if speed_kts > 90.0)
        );
    }

    #[test]
    fn tracker_updates_and_prunes_stale_aircraft() {
        let mut tracker = AdsbTracker::new();
        assert!(tracker.is_empty());
        let f1 =
            decode_df17_frame(&build_df17(0x111111, [11 << 3, 0x05, 0x10, 0, 0, 0, 0])).unwrap();
        let f2 =
            decode_df17_frame(&build_df17(0x222222, [11 << 3, 0x05, 0x10, 0, 0, 0, 0])).unwrap();
        tracker.update(&f1, 1_000);
        tracker.update(&f2, 5_000);
        assert_eq!(tracker.len(), 2);
        assert_eq!(tracker.prune_stale(6_000, 2_000), 1);
        assert!(tracker.get(IcaoAddress(0x111111)).is_none());
        assert!(tracker.get(IcaoAddress(0x222222)).is_some());
    }

    #[test]
    fn decode_velocity_reference_frames_and_subtypes() {
        let assert_vel = |frame: &[u8; 14], exp_spd: f64, exp_hdg: f64| {
            let decoded = decode_df17_frame(frame).unwrap();
            match decoded.payload {
                AdsbPayload::AirborneVelocity {
                    speed_kts,
                    heading_deg,
                } => {
                    assert!((speed_kts - exp_spd).abs() < 0.05, "speed={speed_kts}");
                    assert!((heading_deg - exp_hdg).abs() < 0.05, "hdg={heading_deg}");
                }
                other => panic!("unexpected payload: {other:?}"),
            }
        };

        // TC 19, ST 1 reference frame: 159.20 kt, 182.88 deg.
        let st1 = [
            0x8D, 0x48, 0x50, 0x20, 0x99, 0x44, 0x09, 0x94, 0x08, 0x38, 0x17, 0x5B, 0x28, 0x4F,
        ];
        assert_vel(&st1, 159.20, 182.88);

        // TC 19, ST 3 reference frame: TAS 375 kt, heading 243.98 deg.
        let st3 = [
            0x8D, 0xA0, 0x5F, 0x21, 0x9B, 0x06, 0xB6, 0xAF, 0x18, 0x94, 0x00, 0xCB, 0xC3, 0x3F,
        ];
        assert_vel(&st3, 375.0, 243.98);

        // TC 19, ST 2 supersonic (x4): ew_raw=101 -> 400 kt E, ns_raw=1 -> 0 kt N.
        let st2 = build_df17(0xABCDEF, [(19 << 3) | 2, 0, 101, 0, 0x20, 0, 0]);
        assert_vel(&st2, 400.0, 90.0);

        // Missing V-NS component (ns_raw=0) must not produce a valid velocity.
        let missing_ns = build_df17(0xABCDEF, [(19 << 3) | 1, 0, 101, 0, 0, 0, 0]);
        assert_eq!(
            decode_df17_frame(&missing_ns).unwrap().payload,
            AdsbPayload::Other { type_code: 19 }
        );
    }

    #[test]
    fn decode_airborne_position_reference_altitude() {
        // Published TC 11 even/odd reference frames at 38000 ft.
        let even = [
            0x8D, 0x40, 0x62, 0x1D, 0x58, 0xC3, 0x82, 0xD6, 0x90, 0xC8, 0xAC, 0x28, 0x63, 0xA7,
        ];
        let odd = [
            0x8D, 0x40, 0x62, 0x1D, 0x58, 0xC3, 0x86, 0x43, 0x5C, 0xC4, 0x12, 0x69, 0x2A, 0xD6,
        ];
        for frame in [&even, &odd] {
            let decoded = decode_df17_frame(frame).unwrap();
            assert_eq!(
                decoded.payload,
                AdsbPayload::AirbornePosition {
                    altitude_ft: Some(38_000)
                }
            );
        }

        // ALT=0 with non-zero T/F/CPR bits and Q=0 frames report no altitude.
        let no_alt = build_df17(0xABCDEF, [11 << 3, 0x00, 0x0F, 0, 0, 0, 0]);
        let decoded_none = decode_df17_frame(&no_alt).unwrap();
        assert_eq!(
            decoded_none.payload,
            AdsbPayload::AirbornePosition { altitude_ft: None }
        );
        let mut tracker = AdsbTracker::new();
        tracker.update(&decoded_none, 1_000);
        assert_eq!(
            tracker.get(IcaoAddress(0xABCDEF)).unwrap().altitude_ft,
            None
        );

        let q0 = build_df17(0xABCDEF, [11 << 3, 0xC2, 0x80, 0, 0, 0, 0]);
        assert_eq!(
            decode_df17_frame(&q0).unwrap().payload,
            AdsbPayload::AirbornePosition { altitude_ft: None }
        );
    }
}
