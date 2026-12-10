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

    /// Pushes a message; on full queue, drops the lowest-priority (oldest seq) item.
    pub fn push(&mut self, priority: u8, payload: T) -> Option<PriorityMsg<T>> {
        let seq = self.next_seq;
        self.next_seq = self.next_seq.wrapping_add(1);
        let incoming = PriorityMsg {
            priority,
            seq,
            payload,
        };

        if self.items.len() < self.capacity {
            self.items.push(incoming);
            return None;
        }

        self.dropped += 1;
        let worst_idx = self.worst_index();
        let worst = &self.items[worst_idx];
        if incoming.priority > worst.priority {
            Some(std::mem::replace(&mut self.items[worst_idx], incoming))
        } else {
            Some(incoming)
        }
    }

    /// Pops the highest-priority message, breaking ties by oldest sequence number.
    pub fn pop(&mut self) -> Option<PriorityMsg<T>> {
        if self.items.is_empty() {
            return None;
        }
        let best_idx = self.best_index();
        Some(self.items.swap_remove(best_idx))
    }

    fn best_index(&self) -> usize {
        self.items
            .iter()
            .enumerate()
            .max_by(|(_, a), (_, b)| a.priority.cmp(&b.priority).then_with(|| b.seq.cmp(&a.seq)))
            .map(|(idx, _)| idx)
            .unwrap_or(0)
    }

    fn worst_index(&self) -> usize {
        self.items
            .iter()
            .enumerate()
            .min_by(|(_, a), (_, b)| a.priority.cmp(&b.priority).then_with(|| a.seq.cmp(&b.seq)))
            .map(|(idx, _)| idx)
            .unwrap_or(0)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn zero_capacity_is_rejected() {
        assert_eq!(
            PriorityMsgQueue::<u8>::new(0).unwrap_err(),
            PriorityMsgError::ZeroCapacity
        );
    }

    #[test]
    fn pops_highest_priority_with_fifo_tie_breaking() {
        let mut q = PriorityMsgQueue::new(4).unwrap();
        assert!(q.push(1, "low").is_none());
        assert!(q.push(5, "high-1").is_none());
        assert!(q.push(5, "high-2").is_none());
        assert_eq!(q.pop().unwrap().payload, "high-1");
        assert_eq!(q.pop().unwrap().payload, "high-2");
        assert_eq!(q.pop().unwrap().payload, "low");
        assert!(q.pop().is_none());
    }

    #[test]
    fn drops_lowest_priority_when_full() {
        let mut q = PriorityMsgQueue::new(2).unwrap();
        q.push(2, "mid");
        q.push(1, "low");
        let evicted = q.push(5, "high").unwrap();
        assert_eq!(evicted.payload, "low");
        let rejected = q.push(2, "equal-incoming").unwrap();
        assert_eq!(rejected.payload, "equal-incoming");
        assert_eq!(q.dropped_count(), 2);
        assert_eq!(q.pop().unwrap().payload, "high");
        assert_eq!(q.pop().unwrap().payload, "mid");
    }
}
