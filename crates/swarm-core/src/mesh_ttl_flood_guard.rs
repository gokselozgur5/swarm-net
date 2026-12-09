use std::collections::{HashSet, VecDeque};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FloodGuardError {
    ZeroCapacity,
    ZeroTtl,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FloodDecision {
    Forward(u8),
    DropDuplicate,
    DropExpired,
}

#[derive(Debug, Clone)]
pub struct MeshTtlFloodGuard {
    capacity: usize,
    order: VecDeque<(u32, u64)>,
    seen: HashSet<(u32, u64)>,
}

impl MeshTtlFloodGuard {
    pub fn new(capacity: usize) -> Result<Self, FloodGuardError> {
        if capacity == 0 {
            return Err(FloodGuardError::ZeroCapacity);
        }
        Ok(Self {
            capacity,
            order: VecDeque::with_capacity(capacity),
            seen: HashSet::with_capacity(capacity),
        })
    }

    pub fn validate_ttl(ttl: u8) -> Result<u8, FloodGuardError> {
        if ttl == 0 {
            return Err(FloodGuardError::ZeroTtl);
        }
        Ok(ttl)
    }

    pub fn evaluate(&mut self, origin_id: u32, seq: u64, ttl: u8) -> FloodDecision {
        if ttl == 0 {
            return FloodDecision::DropExpired;
        }
        let key = (origin_id, seq);
        if self.seen.contains(&key) {
            return FloodDecision::DropDuplicate;
        }
        if self.order.len() == self.capacity {
            if let Some(oldest) = self.order.pop_front() {
                self.seen.remove(&oldest);
            }
        }
        self.order.push_back(key);
        self.seen.insert(key);
        FloodDecision::Forward(ttl - 1)
    }

    pub fn len(&self) -> usize {
        self.order.len()
    }

    pub fn is_empty(&self) -> bool {
        self.order.is_empty()
    }
}
