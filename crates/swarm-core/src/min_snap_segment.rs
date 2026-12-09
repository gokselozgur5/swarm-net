//! Fifth-order minimum-jerk quintic polynomial trajectory segment solver.

use core::fmt;

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum MinSnapError {
    InvalidDuration,
    NonFiniteInput,
}

impl fmt::Display for MinSnapError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidDuration => write!(f, "duration must be finite and > 0"),
            Self::NonFiniteInput => write!(f, "boundary values must be finite"),
        }
    }
}

impl std::error::Error for MinSnapError {}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Boundary1D {
    pub p0: f64,
    pub v0: f64,
    pub a0: f64,
    pub p1: f64,
    pub v1: f64,
    pub a1: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Sample1D {
    pub pos: f64,
    pub vel: f64,
    pub acc: f64,
    pub jerk: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Quintic1D {
    pub coeffs: [f64; 6],
    pub duration: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Sample3D {
    pub pos: [f64; 3],
    pub vel: [f64; 3],
    pub acc: [f64; 3],
    pub jerk: [f64; 3],
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Quintic3D {
    pub x: Quintic1D,
    pub y: Quintic1D,
    pub z: Quintic1D,
}
