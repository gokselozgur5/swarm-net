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

impl LeakyBucketQueue {
    pub fn step_leak(&mut self, dt: f64) -> Result<f64, LeakyBucketError> {
        if !dt.is_finite() || dt < 0.0 {
            return Err(LeakyBucketError::InvalidDeltaTime);
        }
        self.level = (self.level - self.config.drain_rate * dt).max(0.0);
        Ok(self.level)
    }

    pub fn enqueue(&mut self, packet_size: f64, dt: f64) -> Result<bool, LeakyBucketError> {
        if !packet_size.is_finite() || packet_size <= 0.0 {
            return Err(LeakyBucketError::InvalidPacketSize);
        }
        self.step_leak(dt)?;
        if self.level + packet_size <= self.config.capacity {
            self.level += packet_size;
            self.accepted_count += 1;
            Ok(true)
        } else {
            self.dropped_count += 1;
            Ok(false)
        }
    }

    pub fn level(&self) -> f64 {
        self.level
    }

    pub fn dropped_count(&self) -> u64 {
        self.dropped_count
    }

    pub fn accepted_count(&self) -> u64 {
        self.accepted_count
    }

    pub fn pressure_ratio(&self) -> f64 {
        (self.level / self.config.capacity).clamp(0.0, 1.0)
    }
}
