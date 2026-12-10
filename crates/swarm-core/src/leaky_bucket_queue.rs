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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_invalid_config_and_inputs() {
        let bad_cap = LeakyBucketConfig {
            capacity: 0.0,
            drain_rate: 1.0,
        };
        assert_eq!(
            LeakyBucketQueue::new(bad_cap),
            Err(LeakyBucketError::InvalidCapacity)
        );
        let bad_rate = LeakyBucketConfig {
            capacity: 10.0,
            drain_rate: f64::NAN,
        };
        assert_eq!(
            LeakyBucketQueue::new(bad_rate),
            Err(LeakyBucketError::InvalidDrainRate)
        );
        let mut q = LeakyBucketQueue::new(LeakyBucketConfig {
            capacity: 10.0,
            drain_rate: 2.0,
        })
        .unwrap();
        assert_eq!(q.step_leak(-0.1), Err(LeakyBucketError::InvalidDeltaTime));
        assert_eq!(
            q.enqueue(0.0, 0.0),
            Err(LeakyBucketError::InvalidPacketSize)
        );
    }

    #[test]
    fn test_enqueue_drain_overflow_and_pressure() {
        let mut q = LeakyBucketQueue::new(LeakyBucketConfig {
            capacity: 10.0,
            drain_rate: 2.0,
        })
        .unwrap();
        assert_eq!(q.enqueue(6.0, 0.0), Ok(true));
        assert!((q.pressure_ratio() - 0.6).abs() < 1e-12);
        assert_eq!(q.enqueue(5.0, 0.0), Ok(false));
        assert_eq!(q.dropped_count(), 1);
        assert_eq!(q.accepted_count(), 1);
        assert_eq!(q.enqueue(5.0, 1.0), Ok(true));
        assert!((q.level() - 9.0).abs() < 1e-12);
        assert!((q.step_leak(10.0).unwrap() - 0.0).abs() < 1e-12);
    }
}
