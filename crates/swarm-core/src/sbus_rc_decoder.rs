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
