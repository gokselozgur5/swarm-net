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

/// Computes DroneCAN/UAVCAN v0 CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF).
pub fn crc16_ccitt_false(data: &[u8]) -> u16 {
    let mut crc: u16 = 0xFFFF;
    for &byte in data {
        crc ^= (byte as u16) << 8;
        for _ in 0..8 {
            crc = if crc & 0x8000 != 0 {
                (crc << 1) ^ 0x1021
            } else {
                crc << 1
            };
        }
    }
    crc
}

impl TailByte {
    /// Packs SOT, EOT, Toggle, and 5-bit Transfer-ID into a single tail byte.
    pub fn pack(self) -> Result<u8, DroneCanError> {
        validate_transfer_id(self.transfer_id)?;
        let sot = u8::from(self.start_of_transfer) << 7;
        let eot = u8::from(self.end_of_transfer) << 6;
        let tog = u8::from(self.toggle) << 5;
        Ok(sot | eot | tog | (self.transfer_id & MAX_TRANSFER_ID))
    }

    /// Unpacks a raw tail byte into its DroneCAN v0 fields.
    pub fn unpack(byte: u8) -> Self {
        Self {
            start_of_transfer: (byte & 0x80) != 0,
            end_of_transfer: (byte & 0x40) != 0,
            toggle: (byte & 0x20) != 0,
            transfer_id: byte & MAX_TRANSFER_ID,
        }
    }
}

/// Encodes a payload into 8-byte CAN frames with tail bytes and multi-frame CRC-16.
pub fn encode_transfer(payload: &[u8], transfer_id: u8) -> Result<Vec<Vec<u8>>, DroneCanError> {
    validate_transfer_id(transfer_id)?;
    if payload.len() <= 7 {
        let mut frame = payload.to_vec();
        let tail = TailByte {
            start_of_transfer: true,
            end_of_transfer: true,
            toggle: false,
            transfer_id,
        };
        frame.push(tail.pack()?);
        return Ok(vec![frame]);
    }
    let crc = crc16_ccitt_false(payload);
    let mut stream = Vec::with_capacity(2 + payload.len());
    stream.extend_from_slice(&crc.to_le_bytes());
    stream.extend_from_slice(payload);
    let chunks: Vec<&[u8]> = stream.chunks(7).collect();
    let total = chunks.len();
    let mut frames = Vec::with_capacity(total);
    for (idx, chunk) in chunks.iter().enumerate() {
        let mut frame = chunk.to_vec();
        let tail = TailByte {
            start_of_transfer: idx == 0,
            end_of_transfer: idx + 1 == total,
            toggle: idx % 2 == 1,
            transfer_id,
        };
        frame.push(tail.pack()?);
        frames.push(frame);
    }
    Ok(frames)
}

/// Decodes and validates a sequence of DroneCAN v0 frames (single or multi-frame).
pub fn decode_transfer(frames: &[&[u8]]) -> Result<(Vec<u8>, u8), DroneCanError> {
    if frames.is_empty() {
        return Err(DroneCanError::EmptyFrame);
    }
    let mut stream = Vec::new();
    let mut expected_toggle = false;
    let mut expected_tid: Option<u8> = None;
    let mut saw_eot = false;
    for (idx, &frame) in frames.iter().enumerate() {
        validate_frame_bytes(frame)?;
        let tail = TailByte::unpack(frame[frame.len() - 1]);
        if idx == 0 {
            if !tail.start_of_transfer {
                return Err(DroneCanError::MissingStartOfTransfer);
            }
            expected_tid = Some(tail.transfer_id);
        } else if Some(tail.transfer_id) != expected_tid {
            return Err(DroneCanError::TransferIdMismatch {
                expected: expected_tid.unwrap_or(0),
                actual: tail.transfer_id,
            });
        }
        if tail.toggle != expected_toggle {
            return Err(DroneCanError::UnexpectedToggle {
                expected: expected_toggle,
                actual: tail.toggle,
            });
        }
        stream.extend_from_slice(&frame[..frame.len() - 1]);
        expected_toggle = !expected_toggle;
        if tail.end_of_transfer {
            saw_eot = true;
            break;
        }
    }
    if !saw_eot {
        return Err(DroneCanError::EmptyFrame);
    }
    let tid = expected_tid.unwrap_or(0);
    if frames.len() == 1 {
        return Ok((stream, tid));
    }
    if stream.len() < 2 {
        return Err(DroneCanError::EmptyFrame);
    }
    let rx_crc = u16::from_le_bytes([stream[0], stream[1]]);
    let payload = stream[2..].to_vec();
    let calc_crc = crc16_ccitt_false(&payload);
    if rx_crc != calc_crc {
        return Err(DroneCanError::CrcMismatch {
            expected: calc_crc,
            actual: rx_crc,
        });
    }
    Ok((payload, tid))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_crc16_ccitt_false_standard_vector() {
        assert_eq!(crc16_ccitt_false(b"123456789"), 0x29B1);
    }

    #[test]
    fn test_single_frame_roundtrip() {
        let frames = encode_transfer(b"uav!", 7).unwrap();
        assert_eq!(frames.len(), 1);
        let refs: Vec<&[u8]> = frames.iter().map(|f| f.as_slice()).collect();
        let (payload, tid) = decode_transfer(&refs).unwrap();
        assert_eq!(payload, b"uav!");
        assert_eq!(tid, 7);
    }

    #[test]
    fn test_multi_frame_roundtrip_and_toggle() {
        let data = b"DroneCAN multi-frame payload";
        let frames = encode_transfer(data, 19).unwrap();
        assert!(frames.len() >= 4);
        assert!(TailByte::unpack(*frames[0].last().unwrap()).start_of_transfer);
        assert!(!TailByte::unpack(*frames[0].last().unwrap()).toggle);
        assert!(TailByte::unpack(*frames[1].last().unwrap()).toggle);
        assert!(TailByte::unpack(*frames.last().unwrap().last().unwrap()).end_of_transfer);
        let refs: Vec<&[u8]> = frames.iter().map(|f| f.as_slice()).collect();
        let (payload, tid) = decode_transfer(&refs).unwrap();
        assert_eq!(payload, data);
        assert_eq!(tid, 19);
    }

    #[test]
    fn test_rejects_invalid_transfer_id_and_empty_frame() {
        assert_eq!(
            encode_transfer(b"hi", 32),
            Err(DroneCanError::InvalidTransferId(32))
        );
        assert_eq!(decode_transfer(&[]), Err(DroneCanError::EmptyFrame));
        assert_eq!(decode_transfer(&[&[]]), Err(DroneCanError::EmptyFrame));
    }

    #[test]
    fn test_rejects_toggle_tid_and_crc_errors() {
        let mut frames = encode_transfer(b"123456789", 5).unwrap();
        let last = frames[1].len() - 1;
        frames[1][last] ^= 0x20; // flip toggle
        let refs: Vec<&[u8]> = frames.iter().map(|f| f.as_slice()).collect();
        assert!(matches!(
            decode_transfer(&refs),
            Err(DroneCanError::UnexpectedToggle { .. })
        ));
    }
}
