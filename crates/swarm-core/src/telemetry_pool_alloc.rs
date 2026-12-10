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
}
