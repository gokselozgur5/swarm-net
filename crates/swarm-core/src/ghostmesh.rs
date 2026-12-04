//! P2P mesh wire frame and beacon adapter for ghostmesh.

/// 4-byte protocol magic header (`GM01`).
pub const MAGIC: [u8; 4] = *b"GM01";

/// Current ghostmesh wire protocol version.
pub const PROTOCOL_VERSION: u8 = 1;

/// Wire frame payload kind.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum FrameKind {
    Beacon = 1,
    Heartbeat = 2,
    Payload = 3,
}

impl FrameKind {
    pub(crate) fn from_u8(val: u8) -> Result<Self, FrameError> {
        match val {
            1 => Ok(Self::Beacon),
            2 => Ok(Self::Heartbeat),
            3 => Ok(Self::Payload),
            other => Err(FrameError::UnknownKind(other)),
        }
    }
}

/// Errors returned while decoding a ghostmesh wire frame.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum FrameError {
    Truncated,
    InvalidMagic,
    UnsupportedVersion(u8),
    UnknownKind(u8),
}

/// Fixed-header P2P mesh wire frame.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct WireFrame {
    pub kind: FrameKind,
    pub sender_id: u32,
    pub seq: u32,
    pub payload: Vec<u8>,
}
