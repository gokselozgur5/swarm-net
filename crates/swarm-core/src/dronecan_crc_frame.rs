//! DroneCAN/UAVCAN v0 CRC-16/CCITT-FALSE and tail-byte frame codec.

use std::fmt;

/// Maximum valid 5-bit DroneCAN transfer ID (0..=31).
pub const MAX_TRANSFER_ID: u8 = 31;

/// Errors returned by DroneCAN frame encoding, decoding, and validation.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum DroneCanError {
    EmptyFrame,
    InvalidTransferId(u8),
    UnexpectedToggle { expected: bool, actual: bool },
    TransferIdMismatch { expected: u8, actual: u8 },
    CrcMismatch { expected: u16, actual: u16 },
    MissingStartOfTransfer,
}

impl fmt::Display for DroneCanError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::EmptyFrame => write!(f, "frame must not be empty"),
            Self::InvalidTransferId(id) => write!(f, "transfer_id {id} exceeds 31"),
            Self::UnexpectedToggle { expected, actual } => {
                write!(f, "toggle mismatch: expected {expected}, got {actual}")
            }
            Self::TransferIdMismatch { expected, actual } => {
                write!(f, "transfer_id mismatch: expected {expected}, got {actual}")
            }
            Self::CrcMismatch { expected, actual } => {
                write!(
                    f,
                    "crc mismatch: expected 0x{expected:04x}, got 0x{actual:04x}"
                )
            }
            Self::MissingStartOfTransfer => write!(f, "missing start-of-transfer frame"),
        }
    }
}

impl std::error::Error for DroneCanError {}

/// Decoded DroneCAN v0 tail byte (SOT, EOT, Toggle, Transfer-ID).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TailByte {
    pub start_of_transfer: bool,
    pub end_of_transfer: bool,
    pub toggle: bool,
    pub transfer_id: u8,
}

/// Validates that `transfer_id` fits in 5 bits (0..=31).
pub fn validate_transfer_id(transfer_id: u8) -> Result<(), DroneCanError> {
    if transfer_id > MAX_TRANSFER_ID {
        return Err(DroneCanError::InvalidTransferId(transfer_id));
    }
    Ok(())
}

/// Validates that a raw CAN frame payload is non-empty (contains at least a tail byte).
pub fn validate_frame_bytes(frame: &[u8]) -> Result<(), DroneCanError> {
    if frame.is_empty() {
        return Err(DroneCanError::EmptyFrame);
    }
    Ok(())
}
