//! Bounded-capacity deterministic priority telemetry message queue.

/// Errors returned by [`PriorityMsgQueue`] operations.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PriorityMsgError {
    /// Queue capacity must be greater than zero.
    ZeroCapacity,
}

/// Telemetry message entry ordered by priority (descending) then sequence (ascending).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PriorityMsg<T> {
    pub priority: u8,
    pub seq: u64,
    pub payload: T,
}

/// Bounded priority queue with FIFO tie-breaking and lowest-priority drop-on-full policy.
#[derive(Debug, Clone)]
pub struct PriorityMsgQueue<T> {
    capacity: usize,
    next_seq: u64,
    dropped: u64,
    items: Vec<PriorityMsg<T>>,
}

impl<T> PriorityMsgQueue<T> {
    /// Creates a new queue with the given non-zero capacity.
    pub fn new(capacity: usize) -> Result<Self, PriorityMsgError> {
        if capacity == 0 {
            return Err(PriorityMsgError::ZeroCapacity);
        }
        Ok(Self {
            capacity,
            next_seq: 0,
            dropped: 0,
            items: Vec::with_capacity(capacity),
        })
    }

    pub fn capacity(&self) -> usize {
        self.capacity
    }

    pub fn len(&self) -> usize {
        self.items.len()
    }

    pub fn is_empty(&self) -> bool {
        self.items.is_empty()
    }

    pub fn dropped_count(&self) -> u64 {
        self.dropped
    }
}
