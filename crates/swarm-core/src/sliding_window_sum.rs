use std::collections::VecDeque;

/// Errors returned by [`SlidingWindowSum`] construction or updates.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SlidingWindowError {
    ZeroWindowSize,
    NonFiniteSample,
}

/// Snapshot of the current sliding-window statistics.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WindowSnapshot {
    pub count: usize,
    pub sum: f64,
    pub mean: f64,
    pub min: Option<f64>,
    pub max: Option<f64>,
}

/// Fixed-size O(1) sliding-window sum, moving average, and min/max tracker.
#[derive(Debug, Clone)]
pub struct SlidingWindowSum {
    capacity: usize,
    ring: VecDeque<f64>,
    min_q: VecDeque<(usize, f64)>,
    max_q: VecDeque<(usize, f64)>,
    sum: f64,
    seq: usize,
}

impl SlidingWindowSum {
    /// Creates a new tracker with the given non-zero window capacity.
    pub fn new(capacity: usize) -> Result<Self, SlidingWindowError> {
        if capacity == 0 {
            return Err(SlidingWindowError::ZeroWindowSize);
        }
        Ok(Self {
            capacity,
            ring: VecDeque::with_capacity(capacity),
            min_q: VecDeque::with_capacity(capacity),
            max_q: VecDeque::with_capacity(capacity),
            sum: 0.0,
            seq: 0,
        })
    }
}
