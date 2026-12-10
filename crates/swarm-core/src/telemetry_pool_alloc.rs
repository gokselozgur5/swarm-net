#[derive(Debug, Clone, PartialEq, Eq)]
pub enum PoolError {
    ZeroCapacity,
    Exhausted,
    InvalidHandle(usize),
    DoubleFree(usize),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PoolStats {
    pub capacity: usize,
    pub allocated: usize,
    pub free: usize,
    pub high_watermark: usize,
    pub utilization_bps: u32,
}

#[derive(Debug, Clone)]
pub struct TelemetryPoolAlloc {
    capacity: usize,
    free_list: Vec<usize>,
    in_use: Vec<bool>,
    allocated: usize,
    high_watermark: usize,
}

impl TelemetryPoolAlloc {
    pub fn new(capacity: usize) -> Result<Self, PoolError> {
        if capacity == 0 {
            return Err(PoolError::ZeroCapacity);
        }
        let free_list = (0..capacity).rev().collect();
        Ok(Self {
            capacity,
            free_list,
            in_use: vec![false; capacity],
            allocated: 0,
            high_watermark: 0,
        })
    }

    pub fn allocate(&mut self) -> Result<usize, PoolError> {
        let slot = self.free_list.pop().ok_or(PoolError::Exhausted)?;
        self.in_use[slot] = true;
        self.allocated += 1;
        if self.allocated > self.high_watermark {
            self.high_watermark = self.allocated;
        }
        Ok(slot)
    }

    pub fn release(&mut self, handle: usize) -> Result<(), PoolError> {
        if handle >= self.capacity {
            return Err(PoolError::InvalidHandle(handle));
        }
        if !self.in_use[handle] {
            return Err(PoolError::DoubleFree(handle));
        }
        self.in_use[handle] = false;
        self.allocated -= 1;
        self.free_list.push(handle);
        Ok(())
    }

    pub fn is_allocated(&self, handle: usize) -> bool {
        handle < self.capacity && self.in_use[handle]
    }

    pub fn stats(&self) -> PoolStats {
        let utilization_bps = ((self.allocated as u64 * 10_000) / self.capacity as u64) as u32;
        PoolStats {
            capacity: self.capacity,
            allocated: self.allocated,
            free: self.capacity - self.allocated,
            high_watermark: self.high_watermark,
            utilization_bps,
        }
    }
}
