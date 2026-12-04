//! Lucas-Kanade optical flow and ego-velocity estimation for 2D grayscale frames.

use std::fmt;

/// 2D optical flow displacement vector in pixels per frame.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FlowVector {
    pub dx: f32,
    pub dy: f32,
}

/// Configuration for window-based Lucas-Kanade optical flow.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FlowConfig {
    pub window_radius: usize,
    pub min_determinant: f32,
}

impl Default for FlowConfig {
    fn default() -> Self {
        Self {
            window_radius: 2,
            min_determinant: 1e-4,
        }
    }
}

/// Errors returned by optical flow operations.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum OpticalFlowError {
    InvalidDimensions,
    BufferLengthMismatch,
    NonPositiveParameter,
}

impl fmt::Display for OpticalFlowError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidDimensions => write!(f, "frame dimensions must be at least 3x3"),
            Self::BufferLengthMismatch => write!(f, "frame buffer length does not match width * height"),
            Self::NonPositiveParameter => write!(f, "focal length, altitude, and dt must be positive"),
        }
    }
}

impl std::error::Error for OpticalFlowError {}
