#[derive(Debug, Clone, PartialEq, Eq)]
pub enum MavlinkCrcError {
    EmptyPayload,
    PayloadTooLarge(usize),
    FrameTooShort(usize),
    CrcMismatch { expected: u16, actual: u16 },
}

pub const MAX_PAYLOAD_LEN: usize = 255;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MavlinkFrameHeader {
    pub seq: u8,
    pub sys_id: u8,
    pub comp_id: u8,
    pub msg_id: u32,
}

#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct MavlinkSeqTracker {
    pub last_seq: Option<u8>,
    pub total_gaps: u64,
}

pub fn validate_payload(payload: &[u8]) -> Result<(), MavlinkCrcError> {
    if payload.is_empty() {
        return Err(MavlinkCrcError::EmptyPayload);
    }
    if payload.len() > MAX_PAYLOAD_LEN {
        return Err(MavlinkCrcError::PayloadTooLarge(payload.len()));
    }
    Ok(())
}

pub fn crc16_mcrf4xx(data: &[u8], crc_extra: Option<u8>) -> u16 {
    let mut crc: u16 = 0xFFFF;
    for &b in data.iter().chain(crc_extra.iter()) {
        let mut tmp = b ^ (crc & 0xFF) as u8;
        tmp ^= tmp << 4;
        crc = (crc >> 8) ^ ((tmp as u16) << 8) ^ ((tmp as u16) << 3) ^ ((tmp as u16) >> 4);
    }
    crc
}

impl MavlinkSeqTracker {
    pub fn record(&mut self, seq: u8) -> u64 {
        let gap = match self.last_seq {
            Some(prev) => seq.wrapping_sub(prev).saturating_sub(1) as u64,
            None => 0,
        };
        self.last_seq = Some(seq);
        self.total_gaps += gap;
        gap
    }
}

pub fn encode_mavlink_frame(
    hdr: MavlinkFrameHeader,
    payload: &[u8],
    crc_extra: u8,
) -> Result<Vec<u8>, MavlinkCrcError> {
    validate_payload(payload)?;
    let mut frame = Vec::with_capacity(6 + payload.len() + 2);
    frame.extend_from_slice(&[payload.len() as u8, hdr.seq, hdr.sys_id, hdr.comp_id]);
    frame.extend_from_slice(&hdr.msg_id.to_le_bytes()[..2]);
    frame.extend_from_slice(payload);
    let crc = crc16_mcrf4xx(&frame, Some(crc_extra));
    frame.extend_from_slice(&crc.to_le_bytes());
    Ok(frame)
}

pub fn verify_mavlink_frame<'a>(
    frame: &'a [u8],
    crc_extra: u8,
    tracker: &mut MavlinkSeqTracker,
) -> Result<(MavlinkFrameHeader, &'a [u8], u64), MavlinkCrcError> {
    if frame.len() < 9 {
        return Err(MavlinkCrcError::FrameTooShort(frame.len()));
    }
    let body = &frame[..frame.len() - 2];
    let actual = u16::from_le_bytes([frame[frame.len() - 2], frame[frame.len() - 1]]);
    let expected = crc16_mcrf4xx(body, Some(crc_extra));
    if actual != expected {
        return Err(MavlinkCrcError::CrcMismatch { expected, actual });
    }
    let hdr = MavlinkFrameHeader {
        seq: body[1],
        sys_id: body[2],
        comp_id: body[3],
        msg_id: u16::from_le_bytes([body[4], body[5]]) as u32,
    };
    let gap = tracker.record(hdr.seq);
    Ok((hdr, &body[6..], gap))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_crc16_known_vector() {
        assert_eq!(crc16_mcrf4xx(b"123456789", None), 0x6F91);
    }

    #[test]
    fn test_encode_verify_and_seq_wrap() {
        let mut tracker = MavlinkSeqTracker::default();
        let h1 = MavlinkFrameHeader {
            seq: 254,
            sys_id: 1,
            comp_id: 1,
            msg_id: 30,
        };
        let f1 = encode_mavlink_frame(h1, b"ok", 50).unwrap();
        let (_, p1, gap1) = verify_mavlink_frame(&f1, 50, &mut tracker).unwrap();
        assert_eq!((p1, gap1), (b"ok".as_slice(), 0));

        let h2 = MavlinkFrameHeader {
            seq: 1,
            sys_id: 1,
            comp_id: 1,
            msg_id: 30,
        };
        let f2 = encode_mavlink_frame(h2, b"ok", 50).unwrap();
        let (_, _, gap2) = verify_mavlink_frame(&f2, 50, &mut tracker).unwrap();
        assert_eq!((gap2, tracker.total_gaps), (2, 2));
        assert!(matches!(
            verify_mavlink_frame(&f2, 51, &mut tracker),
            Err(MavlinkCrcError::CrcMismatch { .. })
        ));
    }

    #[test]
    fn test_payload_guards() {
        let hdr = MavlinkFrameHeader {
            seq: 0,
            sys_id: 1,
            comp_id: 1,
            msg_id: 0,
        };
        assert_eq!(
            encode_mavlink_frame(hdr, b"", 0),
            Err(MavlinkCrcError::EmptyPayload)
        );
        assert_eq!(
            encode_mavlink_frame(hdr, &[0u8; 256], 0),
            Err(MavlinkCrcError::PayloadTooLarge(256))
        );
    }
}
