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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_zero_capacity() {
        assert_eq!(
            TelemetryPoolAlloc::new(0).unwrap_err(),
            PoolError::ZeroCapacity
        );
    }

    #[test]
    fn allocate_release_and_watermark() {
        let mut pool = TelemetryPoolAlloc::new(3).unwrap();
        let h0 = pool.allocate().unwrap();
        let h1 = pool.allocate().unwrap();
        assert_eq!(pool.stats().high_watermark, 2);
        assert_eq!(pool.stats().utilization_bps, 6666);
        pool.release(h0).unwrap();
        assert!(!pool.is_allocated(h0));
        assert!(pool.is_allocated(h1));
        assert_eq!(pool.stats().high_watermark, 2);
    }

    #[test]
    fn rejects_exhaustion_invalid_and_double_free() {
        let mut pool = TelemetryPoolAlloc::new(1).unwrap();
        let h = pool.allocate().unwrap();
        assert_eq!(pool.allocate().unwrap_err(), PoolError::Exhausted);
        assert_eq!(pool.release(99).unwrap_err(), PoolError::InvalidHandle(99));
        pool.release(h).unwrap();
        assert_eq!(pool.release(h).unwrap_err(), PoolError::DoubleFree(h));
    }
}
