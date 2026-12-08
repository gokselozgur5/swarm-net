//! MAVLink v2 frame codec and core message primitives.

/// MAVLink v2 start-of-frame marker.
pub const MAVLINK_V2_STX: u8 = 0xFD;

/// Errors returned during MAVLink frame encoding or decoding.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum MavlinkError {
    BufferTooShort,
    InvalidStartByte(u8),
    UnsupportedIncompatFlags(u8),
    InvalidPayloadLength(usize),
    InvalidMessageId(u32),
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

/// Encodes a MAVLink v2 frame into a byte vector.
pub fn encode_v2(
    seq: u8,
    sysid: u8,
    compid: u8,
    msgid: u32,
    crc_extra: u8,
    payload: &[u8],
) -> Result<Vec<u8>, MavlinkError> {
    let len = u8::try_from(payload.len())
        .map_err(|_| MavlinkError::InvalidPayloadLength(payload.len()))?;
    if msgid > 0xffffff {
        return Err(MavlinkError::InvalidMessageId(msgid));
    }
    let mut frame = Vec::with_capacity(12 + payload.len());
    frame.push(MAVLINK_V2_STX);
    frame.push(len);
    frame.push(0); // incompat_flags
    frame.push(0); // compat_flags
    frame.push(seq);
    frame.push(sysid);
    frame.push(compid);
    let id_bytes = msgid.to_le_bytes();
    frame.extend_from_slice(&id_bytes[..3]);
    frame.extend_from_slice(payload);
    let crc = crc16_mcrf4xx(&frame[1..], crc_extra);
    frame.extend_from_slice(&crc.to_le_bytes());
    Ok(frame)
}

/// Decodes and validates a MAVLink v2 frame, returning header and payload slice.
pub fn decode_v2(buf: &[u8], crc_extra: u8) -> Result<(MavlinkHeader, &[u8]), MavlinkError> {
    if buf.len() < 12 {
        return Err(MavlinkError::BufferTooShort);
    }
    if buf[0] != MAVLINK_V2_STX {
        return Err(MavlinkError::InvalidStartByte(buf[0]));
    }
    if buf[2] != 0 {
        return Err(MavlinkError::UnsupportedIncompatFlags(buf[2]));
    }
    let len = buf[1] as usize;
    if buf.len() < 12 + len {
        return Err(MavlinkError::BufferTooShort);
    }
    let expected = crc16_mcrf4xx(&buf[1..10 + len], crc_extra);
    let actual = u16::from_le_bytes([buf[10 + len], buf[11 + len]]);
    if expected != actual {
        return Err(MavlinkError::ChecksumMismatch { expected, actual });
    }
    let header = MavlinkHeader {
        len: buf[1],
        incompat_flags: buf[2],
        compat_flags: buf[3],
        seq: buf[4],
        sysid: buf[5],
        compid: buf[6],
        msgid: u32::from_le_bytes([buf[7], buf[8], buf[9], 0]),
    };
    Ok((header, &buf[10..10 + len]))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn incompatible_headers_are_rejected_before_payload_processing() {
        let mut header = [0; 12];
        header[0] = MAVLINK_V2_STX;
        for flags in [1, 128, 255] {
            header[2] = flags;
            assert_eq!(
                decode_v2(&header, 0),
                Err(MavlinkError::UnsupportedIncompatFlags(flags))
            );
        }
    }

    #[test]
    fn rejects_fields_that_do_not_fit_the_header() {
        assert_eq!(
            encode_v2(0, 1, 1, 0, 0, &[0; 256]),
            Err(MavlinkError::InvalidPayloadLength(256))
        );
        assert!(encode_v2(0, 1, 1, 0x1000000, 0, &[]).is_err());
        let frame = encode_v2(0, 1, 1, 0xffffff, 0, &[42; 255]).unwrap();
        let (header, payload) = decode_v2(&frame, 0).unwrap();
        assert_eq!(header.msgid, 0xffffff);
        assert_eq!(payload, &[42; 255]);
    }

    #[test]
    fn heartbeat_roundtrip_v2() {
        let hb = Heartbeat {
            custom_mode: 42,
            mav_type: 2,
            autopilot: 12,
            base_mode: 81,
            system_status: 4,
            mavlink_version: 3,
        };
        let raw = encode_v2(
            7,
            1,
            1,
            Heartbeat::MSG_ID,
            Heartbeat::CRC_EXTRA,
            &hb.to_bytes(),
        )
        .unwrap();
        let (hdr, payload) = decode_v2(&raw, Heartbeat::CRC_EXTRA).unwrap();
        assert_eq!(hdr.seq, 7);
        assert_eq!(hdr.sysid, 1);
        assert_eq!(hdr.msgid, Heartbeat::MSG_ID);
        assert_eq!(Heartbeat::from_bytes(payload).unwrap(), hb);
    }

    #[test]
    fn decode_rejects_bad_crc_and_short_buffer() {
        let mut raw =
            encode_v2(0, 1, 1, Heartbeat::MSG_ID, Heartbeat::CRC_EXTRA, &[0u8; 9]).unwrap();
        let last = raw.len() - 1;
        raw[last] ^= 0xFF;
        assert!(matches!(
            decode_v2(&raw, Heartbeat::CRC_EXTRA),
            Err(MavlinkError::ChecksumMismatch { .. })
        ));
        assert_eq!(
            decode_v2(&[MAVLINK_V2_STX; 4], 0),
            Err(MavlinkError::BufferTooShort)
        );
        assert_eq!(
            decode_v2(&[0xFE; 12], 0),
            Err(MavlinkError::InvalidStartByte(0xFE))
        );
    }
}
