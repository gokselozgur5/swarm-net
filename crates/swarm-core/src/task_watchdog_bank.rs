//! Multi-channel software task watchdog bank for UAV flight-stack health.

/// Errors returned by [`TaskWatchdogBank`] operations.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum WatchdogError {
    DuplicateChannel(u8),
    UnknownChannel(u8),
    InvalidTimeout(f64),
    InvalidTimestamp(f64),
    ChannelLimitExceeded,
}

/// Single monitored subsystem watchdog channel.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WatchdogChannel {
    pub id: u8,
    pub timeout_s: f64,
    pub last_pet_s: f64,
    pub tripped: bool,
}

/// Multi-channel software task watchdog bank (up to 64 channels).
#[derive(Debug, Clone, Default)]
pub struct TaskWatchdogBank {
    channels: Vec<WatchdogChannel>,
}

impl TaskWatchdogBank {
    /// Creates an empty watchdog bank.
    pub fn new() -> Self {
        Self {
            channels: Vec::new(),
        }
    }

    pub(crate) fn validate_timeout(timeout_s: f64) -> Result<f64, WatchdogError> {
        if !timeout_s.is_finite() || timeout_s <= 0.0 {
            return Err(WatchdogError::InvalidTimeout(timeout_s));
        }
        Ok(timeout_s)
    }

    pub(crate) fn validate_timestamp(now_s: f64) -> Result<f64, WatchdogError> {
        if !now_s.is_finite() {
            return Err(WatchdogError::InvalidTimestamp(now_s));
        }
        Ok(now_s)
    }

    /// Registers a new subsystem channel (up to 64 total, id < 64).
    pub fn register(&mut self, id: u8, timeout_s: f64, now_s: f64) -> Result<(), WatchdogError> {
        Self::validate_timeout(timeout_s)?;
        Self::validate_timestamp(now_s)?;
        if id >= 64 || self.channels.len() >= 64 {
            return Err(WatchdogError::ChannelLimitExceeded);
        }
        if self.channels.iter().any(|c| c.id == id) {
            return Err(WatchdogError::DuplicateChannel(id));
        }
        self.channels.push(WatchdogChannel {
            id,
            timeout_s,
            last_pet_s: now_s,
            tripped: false,
        });
        Ok(())
    }

    /// Pets/kicks a channel at `now_s`, clearing its tripped state.
    pub fn pet(&mut self, id: u8, now_s: f64) -> Result<(), WatchdogError> {
        Self::validate_timestamp(now_s)?;
        let ch = self
            .channels
            .iter_mut()
            .find(|c| c.id == id)
            .ok_or(WatchdogError::UnknownChannel(id))?;
        ch.last_pet_s = now_s;
        ch.tripped = false;
        Ok(())
    }

    /// Evaluates all channels against `now_s` and returns the tripped-channel bitmask.
    pub fn evaluate_expired(&mut self, now_s: f64) -> Result<u64, WatchdogError> {
        Self::validate_timestamp(now_s)?;
        let mut mask = 0u64;
        for ch in &mut self.channels {
            if now_s - ch.last_pet_s > ch.timeout_s {
                ch.tripped = true;
            }
            if ch.tripped {
                mask |= 1u64 << ch.id;
            }
        }
        Ok(mask)
    }

    /// Returns `true` when no registered channel is currently tripped.
    pub fn all_healthy(&self) -> bool {
        self.channels.iter().all(|c| !c.tripped)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn register_and_guards() {
        let mut bank = TaskWatchdogBank::new();
        assert_eq!(
            bank.register(0, 0.0, 1.0),
            Err(WatchdogError::InvalidTimeout(0.0))
        );
        assert!(matches!(
            bank.register(0, f64::NAN, 1.0),
            Err(WatchdogError::InvalidTimeout(_))
        ));
        assert_eq!(
            bank.register(0, 1.0, f64::INFINITY),
            Err(WatchdogError::InvalidTimestamp(f64::INFINITY))
        );
        assert_eq!(
            bank.register(64, 1.0, 0.0),
            Err(WatchdogError::ChannelLimitExceeded)
        );
        assert!(bank.register(0, 0.5, 10.0).is_ok());
        assert_eq!(
            bank.register(0, 0.5, 10.0),
            Err(WatchdogError::DuplicateChannel(0))
        );
    }

    #[test]
    fn pet_and_expiry_bitmask() {
        let mut bank = TaskWatchdogBank::new();
        bank.register(0, 1.0, 0.0).unwrap();
        bank.register(3, 2.0, 0.0).unwrap();
        assert_eq!(bank.evaluate_expired(1.5).unwrap(), 1u64 << 0);
        assert!(!bank.all_healthy());
        bank.pet(0, 1.6).unwrap();
        assert_eq!(bank.evaluate_expired(1.8).unwrap(), 0);
        assert!(bank.all_healthy());
        assert_eq!(bank.pet(9, 1.8), Err(WatchdogError::UnknownChannel(9)));
    }
}
