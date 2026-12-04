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
