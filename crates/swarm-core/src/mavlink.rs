//! MAVLink v2 frame codec and core message primitives.

/// MAVLink v2 start-of-frame marker.
pub const MAVLINK_V2_STX: u8 = 0xFD;

/// Errors returned during MAVLink frame encoding or decoding.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum MavlinkError {
    BufferTooShort,
    InvalidStartByte(u8),
    InvalidPayloadLength(usize),
    ChecksumMismatch { expected: u16, actual: u16 },
    UnsupportedMessageId(u32),
}

/// Decoded MAVLink v2 frame header (10 bytes).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MavlinkHeader {
    pub len: u8,
    pub incompat_flags: u8,
    pub compat_flags: u8,
    pub seq: u8,
    pub sysid: u8,
    pub compid: u8,
    pub msgid: u32,
}

/// Computes MAVLink CRC-16/MCRF4XX over `data` plus `crc_extra`.
pub fn crc16_mcrf4xx(data: &[u8], crc_extra: u8) -> u16 {
    let mut crc: u16 = 0xFFFF;
    for &b in data.iter().chain(std::iter::once(&crc_extra)) {
        let mut tmp = b ^ (crc as u8);
        tmp ^= tmp << 4;
        crc = (crc >> 8) ^ ((tmp as u16) << 8) ^ ((tmp as u16) << 3) ^ ((tmp as u16) >> 4);
    }
    crc
}

/// MAVLink HEARTBEAT message (ID 0, CRC_EXTRA 50).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Heartbeat {
    pub custom_mode: u32,
    pub mav_type: u8,
    pub autopilot: u8,
    pub base_mode: u8,
    pub system_status: u8,
    pub mavlink_version: u8,
}

impl Heartbeat {
    pub const MSG_ID: u32 = 0;
    pub const CRC_EXTRA: u8 = 50;

    pub fn to_bytes(&self) -> [u8; 9] {
        let mut out = [0u8; 9];
        out[0..4].copy_from_slice(&self.custom_mode.to_le_bytes());
        out[4] = self.mav_type;
        out[5] = self.autopilot;
        out[6] = self.base_mode;
        out[7] = self.system_status;
        out[8] = self.mavlink_version;
        out
    }

    pub fn from_bytes(b: &[u8]) -> Result<Self, MavlinkError> {
        if b.len() < 9 {
            return Err(MavlinkError::InvalidPayloadLength(b.len()));
        }
        Ok(Self {
            custom_mode: u32::from_le_bytes([b[0], b[1], b[2], b[3]]),
            mav_type: b[4],
            autopilot: b[5],
            base_mode: b[6],
            system_status: b[7],
            mavlink_version: b[8],
        })
    }
}
