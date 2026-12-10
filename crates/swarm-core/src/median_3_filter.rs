//! Branch-minimal 3-point and 5-point streaming median spike-rejection filter.

/// Supported streaming median window sizes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MedianWindow {
    Three,
    Five,
}

/// Errors returned by [`Median3Filter`] on invalid sensor input.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MedianFilterError {
    NonFiniteInput,
}

/// Streaming median filter for high-rate 1 kHz IMU, barometer, and sonar samples.
#[derive(Debug, Clone)]
pub struct Median3Filter {
    window: MedianWindow,
    buf: [f64; 5],
    head: usize,
    count: usize,
    last_valid: Option<f64>,
}

impl Median3Filter {
    /// Creates a new streaming median filter for the given window size.
    pub fn new(window: MedianWindow) -> Self {
        Self {
            window,
            buf: [0.0; 5],
            head: 0,
            count: 0,
            last_valid: None,
        }
    }

    /// Validates that an incoming sample is finite.
    pub fn validate_sample(sample: f64) -> Result<f64, MedianFilterError> {
        if sample.is_finite() {
            Ok(sample)
        } else {
            Err(MedianFilterError::NonFiniteInput)
        }
    }
}
