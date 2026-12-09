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
