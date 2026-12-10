//! Motorola S-record (S0/S1/S2/S3/S7/S8/S9) parser and encoder.

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SrecType {
    S0,
    S1,
    S2,
    S3,
    S7,
    S8,
    S9,
}

impl SrecType {
    pub fn from_char(c: char) -> Result<Self, SrecError> {
        match c {
            '0' => Ok(Self::S0),
            '1' => Ok(Self::S1),
            '2' => Ok(Self::S2),
            '3' => Ok(Self::S3),
            '7' => Ok(Self::S7),
            '8' => Ok(Self::S8),
            '9' => Ok(Self::S9),
            _ => Err(SrecError::InvalidType),
        }
    }

    pub fn addr_len(self) -> usize {
        match self {
            Self::S0 | Self::S1 | Self::S9 => 2,
            Self::S2 | Self::S8 => 3,
            Self::S3 | Self::S7 => 4,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SrecRecord {
    pub record_type: SrecType,
    pub address: u32,
    pub data: Vec<u8>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SrecError {
    MissingStart,
    InvalidType,
    InvalidHex,
    LengthMismatch,
    BadChecksum,
}
