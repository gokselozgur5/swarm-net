//! 2D and 3D Morton Z-order bit-interleaving spatial codec.

use std::fmt;

/// Maximum coordinate value for 10-bit 3D Morton encoding (0..=1023).
pub const MAX_3D_COORD: u16 = 0x03FF;

/// Errors returned by Morton coordinate validation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MortonError {
    /// Coordinate exceeds the supported bit-width for the selected dimension.
    CoordinateOutOfRange {
        axis: &'static str,
        value: u16,
        max: u16,
    },
}

impl fmt::Display for MortonError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::CoordinateOutOfRange { axis, value, max } => {
                write!(f, "coordinate {axis}={value} exceeds max {max}")
            }
        }
    }
}

impl std::error::Error for MortonError {}

/// Validated 2D 16-bit coordinates for 32-bit Morton Z-order indexing.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Morton2D {
    pub x: u16,
    pub y: u16,
}

/// Validated 3D 10-bit coordinates for 30-bit Morton Z-order indexing.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Morton3D {
    pub x: u16,
    pub y: u16,
    pub z: u16,
}

impl Morton3D {
    /// Constructs a 3D coordinate after checking 10-bit bounds.
    pub fn new(x: u16, y: u16, z: u16) -> Result<Self, MortonError> {
        for (axis, value) in [("x", x), ("y", y), ("z", z)] {
            if value > MAX_3D_COORD {
                return Err(MortonError::CoordinateOutOfRange {
                    axis,
                    value,
                    max: MAX_3D_COORD,
                });
            }
        }
        Ok(Self { x, y, z })
    }
}

fn part1by1(n: u16) -> u32 {
    let mut x = n as u32;
    x = (x | (x << 8)) & 0x00FF_00FF;
    x = (x | (x << 4)) & 0x0F0F_0F0F;
    x = (x | (x << 2)) & 0x3333_3333;
    (x | (x << 1)) & 0x5555_5555
}

fn compact1by1(code: u32) -> u16 {
    let mut x = code & 0x5555_5555;
    x = (x | (x >> 1)) & 0x3333_3333;
    x = (x | (x >> 2)) & 0x0F0F_0F0F;
    x = (x | (x >> 4)) & 0x00FF_00FF;
    ((x | (x >> 8)) & 0x0000_FFFF) as u16
}

/// Encodes 2D 16-bit coordinates into a 32-bit Morton Z-order code.
pub fn encode_2d(x: u16, y: u16) -> u32 {
    part1by1(x) | (part1by1(y) << 1)
}

/// Decodes a 32-bit Morton Z-order code into 2D 16-bit coordinates.
pub fn decode_2d(code: u32) -> Morton2D {
    Morton2D {
        x: compact1by1(code),
        y: compact1by1(code >> 1),
    }
}

fn part1by2(n: u16) -> u32 {
    let mut x = (n as u32) & 0x0000_03FF;
    x = (x | (x << 16)) & 0x0300_00FF;
    x = (x | (x << 8)) & 0x0300_F00F;
    x = (x | (x << 4)) & 0x030C_30C3;
    (x | (x << 2)) & 0x0924_9249
}

fn compact1by2(code: u32) -> u16 {
    let mut x = code & 0x0924_9249;
    x = (x | (x >> 2)) & 0x030C_30C3;
    x = (x | (x >> 4)) & 0x0300_F00F;
    x = (x | (x >> 8)) & 0x0300_00FF;
    ((x | (x >> 16)) & 0x0000_03FF) as u16
}

/// Encodes 3D 10-bit coordinates into a 30-bit Morton Z-order code.
pub fn encode_3d(x: u16, y: u16, z: u16) -> Result<u32, MortonError> {
    let c = Morton3D::new(x, y, z)?;
    Ok(part1by2(c.x) | (part1by2(c.y) << 1) | (part1by2(c.z) << 2))
}

/// Decodes a 30-bit Morton Z-order code into 3D 10-bit coordinates.
pub fn decode_3d(code: u32) -> Morton3D {
    Morton3D {
        x: compact1by2(code),
        y: compact1by2(code >> 1),
        z: compact1by2(code >> 2),
    }
}
