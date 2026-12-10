#[derive(Debug, Clone, Copy, PartialEq)]
pub enum LeakyBucketError {
    InvalidCapacity,
    InvalidDrainRate,
    InvalidDeltaTime,
    InvalidPacketSize,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LeakyBucketConfig {
    pub capacity: f64,
    pub drain_rate: f64,
}

impl LeakyBucketConfig {
    pub fn validate(&self) -> Result<(), LeakyBucketError> {
        if !self.capacity.is_finite() || self.capacity <= 0.0 {
            return Err(LeakyBucketError::InvalidCapacity);
        }
        if !self.drain_rate.is_finite() || self.drain_rate <= 0.0 {
            return Err(LeakyBucketError::InvalidDrainRate);
        }
        Ok(())
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct LeakyBucketQueue {
    config: LeakyBucketConfig,
    level: f64,
    dropped_count: u64,
    accepted_count: u64,
}

impl LeakyBucketQueue {
    pub fn new(config: LeakyBucketConfig) -> Result<Self, LeakyBucketError> {
        config.validate()?;
        Ok(Self {
            config,
            level: 0.0,
            dropped_count: 0,
            accepted_count: 0,
        })
    }
}
