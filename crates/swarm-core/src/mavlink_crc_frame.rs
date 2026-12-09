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
