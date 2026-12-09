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
}
