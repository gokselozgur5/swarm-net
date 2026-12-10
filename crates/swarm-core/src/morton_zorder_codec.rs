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
