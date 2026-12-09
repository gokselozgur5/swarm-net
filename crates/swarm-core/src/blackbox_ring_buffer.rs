//! Fixed-capacity pre-trigger/post-trigger blackbox flight-recorder ring buffer.

use std::collections::VecDeque;
use std::fmt;

/// Configuration for [`BlackboxRingBuffer`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BlackboxConfig {
    pub capacity: usize,
    pub post_trigger_samples: usize,
}

/// Recording state of [`BlackboxRingBuffer`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BlackboxState {
    Recording,
    PostTriggerCountdown,
    Frozen,
}

/// Validation errors for [`BlackboxRingBuffer`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BlackboxError {
    ZeroCapacity,
    InvalidPostTrigger,
}

impl fmt::Display for BlackboxError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::ZeroCapacity => write!(f, "capacity must be greater than zero"),
            Self::InvalidPostTrigger => write!(f, "post_trigger_samples exceeds capacity"),
        }
    }
}

impl std::error::Error for BlackboxError {}

/// Fixed-capacity ring buffer with crash-freeze latch and chronological export.
#[derive(Debug, Clone)]
pub struct BlackboxRingBuffer<T> {
    config: BlackboxConfig,
    buf: VecDeque<T>,
    state: BlackboxState,
    post_trigger_remaining: usize,
}

impl<T> BlackboxRingBuffer<T> {
    /// Creates a new blackbox ring buffer after validating configuration bounds.
    pub fn new(config: BlackboxConfig) -> Result<Self, BlackboxError> {
        if config.capacity == 0 {
            return Err(BlackboxError::ZeroCapacity);
        }
        if config.post_trigger_samples > config.capacity {
            return Err(BlackboxError::InvalidPostTrigger);
        }
        Ok(Self {
            config,
            buf: VecDeque::with_capacity(config.capacity),
            state: BlackboxState::Recording,
            post_trigger_remaining: 0,
        })
    }

    pub fn capacity(&self) -> usize {
        self.config.capacity
    }

    pub fn len(&self) -> usize {
        self.buf.len()
    }

    pub fn is_empty(&self) -> bool {
        self.buf.is_empty()
    }

    pub fn state(&self) -> BlackboxState {
        self.state
    }

    pub fn is_frozen(&self) -> bool {
        self.state == BlackboxState::Frozen
    }

    pub fn post_trigger_remaining(&self) -> usize {
        self.post_trigger_remaining
    }
}
