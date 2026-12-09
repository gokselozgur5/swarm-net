//! MSPv2 binary frame encoder and decoder with CRC-8/DVB-S2 verification.

/// MSPv2 frame direction marker.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MspDirection {
    Request,
    Response,
    Error,
}

impl MspDirection {
    pub fn to_byte(self) -> u8 {
        match self {
            Self::Request => b'<',
            Self::Response => b'>',
            Self::Error => b'!',
        }
    }

    pub fn from_byte(byte: u8) -> Result<Self, MspError> {
        match byte {
            b'<' => Ok(Self::Request),
            b'>' => Ok(Self::Response),
            b'!' => Ok(Self::Error),
            _ => Err(MspError::InvalidDirection(byte)),
        }
    }
}

/// Decoded MSPv2 frame.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct MspV2Frame {
    pub direction: MspDirection,
    pub flag: u8,
    pub function: u16,
    pub payload: Vec<u8>,
}

/// MSPv2 codec errors.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum MspError {
    TruncatedFrame,
    InvalidPreamble,
    InvalidDirection(u8),
    PayloadTooLarge(usize),
    BadCrc { expected: u8, actual: u8 },
}

/// Compute CRC-8/DVB-S2 (polynomial 0xD5) over a byte slice.
pub fn crc8_dvb_s2(data: &[u8]) -> u8 {
    let mut crc: u8 = 0;
    for &byte in data {
        crc ^= byte;
        for _ in 0..8 {
            crc = if (crc & 0x80) != 0 {
                (crc << 1) ^ 0xD5
            } else {
                crc << 1
            };
        }
    }
    crc
}

/// Encode an MSPv2 frame into wire bytes.
pub fn encode_msp_v2(frame: &MspV2Frame) -> Result<Vec<u8>, MspError> {
    if frame.payload.len() > u16::MAX as usize {
        return Err(MspError::PayloadTooLarge(frame.payload.len()));
    }
    let len = frame.payload.len() as u16;
    let mut out = Vec::with_capacity(9 + frame.payload.len());
    out.extend_from_slice(&[b'$', b'X', frame.direction.to_byte(), frame.flag]);
    out.extend_from_slice(&frame.function.to_le_bytes());
    out.extend_from_slice(&len.to_le_bytes());
    out.extend_from_slice(&frame.payload);
    let crc = crc8_dvb_s2(&out[3..]);
    out.push(crc);
    Ok(out)
}

/// Decode an MSPv2 frame from wire bytes, verifying preamble, direction, length, and CRC.
pub fn decode_msp_v2(raw: &[u8]) -> Result<MspV2Frame, MspError> {
    if raw.len() < 9 {
        return Err(MspError::TruncatedFrame);
    }
    if raw[0] != b'$' || raw[1] != b'X' {
        return Err(MspError::InvalidPreamble);
    }
    let direction = MspDirection::from_byte(raw[2])?;
    let flag = raw[3];
    let function = u16::from_le_bytes([raw[4], raw[5]]);
    let payload_len = u16::from_le_bytes([raw[6], raw[7]]) as usize;
    let total_len = 9 + payload_len;
    if raw.len() < total_len {
        return Err(MspError::TruncatedFrame);
    }
    let expected = crc8_dvb_s2(&raw[3..8 + payload_len]);
    let actual = raw[8 + payload_len];
    if expected != actual {
        return Err(MspError::BadCrc { expected, actual });
    }
    Ok(MspV2Frame {
        direction,
        flag,
        function,
        payload: raw[8..8 + payload_len].to_vec(),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn roundtrip_request_and_response() {
        let frame = MspV2Frame {
            direction: MspDirection::Request,
            flag: 0x01,
            function: 0x1042,
            payload: vec![0xAA, 0xBB, 0xCC],
        };
        let wire = encode_msp_v2(&frame).unwrap();
        assert_eq!(&wire[..3], b"$X<");
        assert_eq!(decode_msp_v2(&wire).unwrap(), frame);

        let err_frame = MspV2Frame {
            direction: MspDirection::Error,
            flag: 0,
            function: 1,
            payload: vec![],
        };
        let err_wire = encode_msp_v2(&err_frame).unwrap();
        assert_eq!(decode_msp_v2(&err_wire).unwrap(), err_frame);
    }

    #[test]
    fn rejects_invalid_preamble_direction_truncated_and_bad_crc() {
        assert_eq!(decode_msp_v2(&[b'$', b'X']), Err(MspError::TruncatedFrame));
        let mut wire = encode_msp_v2(&MspV2Frame {
            direction: MspDirection::Response,
            flag: 0,
            function: 100,
            payload: vec![1, 2],
        })
        .unwrap();
        let last = wire.len() - 1;
        wire[last] ^= 0xFF;
        assert!(matches!(decode_msp_v2(&wire), Err(MspError::BadCrc { .. })));
        wire[2] = b'?';
        assert_eq!(decode_msp_v2(&wire), Err(MspError::InvalidDirection(b'?')));
        wire[0] = b'!';
        assert_eq!(decode_msp_v2(&wire), Err(MspError::InvalidPreamble));
    }
}
