//! 25-byte Futaba S.BUS 16-channel 11-bit RC frame codec.

pub const SBUS_FRAME_LEN: usize = 25;
pub const SBUS_HEADER: u8 = 0x0F;
pub const SBUS_FOOTER: u8 = 0x00;
pub const SBUS_NUM_CHANNELS: usize = 16;
pub const SBUS_MAX_CHANNEL: u16 = 2047;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SbusError {
    InvalidLength(usize),
    InvalidHeader(u8),
    InvalidFooter(u8),
    ChannelOutOfRange { index: usize, value: u16 },
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SbusFrame {
    pub channels: [u16; SBUS_NUM_CHANNELS],
    pub ch17: bool,
    pub ch18: bool,
    pub frame_lost: bool,
    pub failsafe: bool,
}

pub fn validate_frame_bytes(raw: &[u8]) -> Result<(), SbusError> {
    if raw.len() != SBUS_FRAME_LEN {
        return Err(SbusError::InvalidLength(raw.len()));
    }
    if raw[0] != SBUS_HEADER {
        return Err(SbusError::InvalidHeader(raw[0]));
    }
    if raw[SBUS_FRAME_LEN - 1] != SBUS_FOOTER {
        return Err(SbusError::InvalidFooter(raw[SBUS_FRAME_LEN - 1]));
    }
    Ok(())
}

pub fn validate_channels(channels: &[u16; SBUS_NUM_CHANNELS]) -> Result<(), SbusError> {
    for (index, &value) in channels.iter().enumerate() {
        if value > SBUS_MAX_CHANNEL {
            return Err(SbusError::ChannelOutOfRange { index, value });
        }
    }
    Ok(())
}

const FLAG_CH17: u8 = 0x01;
const FLAG_CH18: u8 = 0x02;
const FLAG_FRAME_LOST: u8 = 0x04;
const FLAG_FAILSAFE: u8 = 0x08;

pub fn decode_sbus(raw: &[u8]) -> Result<SbusFrame, SbusError> {
    validate_frame_bytes(raw)?;
    let mut channels = [0u16; SBUS_NUM_CHANNELS];
    for (i, ch) in channels.iter_mut().enumerate() {
        let bit_offset = i * 11;
        let b = 1 + bit_offset / 8;
        let shift = bit_offset % 8;
        let b0 = raw[b] as u32;
        let b1 = raw[b + 1] as u32;
        let b2 = if b + 2 < 23 { raw[b + 2] as u32 } else { 0 };
        *ch = (((b0 | (b1 << 8) | (b2 << 16)) >> shift) & 0x07FF) as u16;
    }
    let flags = raw[23];
    Ok(SbusFrame {
        channels,
        ch17: (flags & FLAG_CH17) != 0,
        ch18: (flags & FLAG_CH18) != 0,
        frame_lost: (flags & FLAG_FRAME_LOST) != 0,
        failsafe: (flags & FLAG_FAILSAFE) != 0,
    })
}

pub fn encode_sbus(frame: &SbusFrame) -> Result<[u8; SBUS_FRAME_LEN], SbusError> {
    validate_channels(&frame.channels)?;
    let mut out = [0u8; SBUS_FRAME_LEN];
    out[0] = SBUS_HEADER;
    for (i, &val) in frame.channels.iter().enumerate() {
        let bit_offset = i * 11;
        let b = 1 + bit_offset / 8;
        let shift = bit_offset % 8;
        let shifted = (val as u32) << shift;
        out[b] |= (shifted & 0xFF) as u8;
        out[b + 1] |= ((shifted >> 8) & 0xFF) as u8;
        if b + 2 < 23 {
            out[b + 2] |= ((shifted >> 16) & 0xFF) as u8;
        }
    }
    let mut flags = 0u8;
    if frame.ch17 { flags |= FLAG_CH17; }
    if frame.ch18 { flags |= FLAG_CH18; }
    if frame.frame_lost { flags |= FLAG_FRAME_LOST; }
    if frame.failsafe { flags |= FLAG_FAILSAFE; }
    out[23] = flags;
    out[24] = SBUS_FOOTER;
    Ok(out)
}
