//! Time-Division Multiple Access (TDMA) slot scheduler for swarm-net.

/// Configuration parameters for a TDMA superframe.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TdmaConfig {
    /// Duration of a single time slot in milliseconds.
    pub slot_duration_ms: u64,
    /// Guard interval between consecutive slots in milliseconds.
    pub guard_time_ms: u64,
    /// Total number of slots in one superframe.
    pub frame_slots: usize,
}

/// Errors returned by TDMA configuration or scheduling operations.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TdmaError {
    /// Slot duration must be greater than zero.
    InvalidSlotDuration,
    /// Guard time must be strictly less than slot duration.
    GuardExceedsSlot,
    /// Frame must contain at least one slot.
    EmptyFrame,
    /// Slot index is out of bounds for the configured frame.
    SlotOutOfBounds,
}

impl TdmaConfig {
    /// Validates the TDMA configuration parameters.
    pub fn validate(&self) -> Result<(), TdmaError> {
        if self.slot_duration_ms == 0 {
            return Err(TdmaError::InvalidSlotDuration);
        }
        if self.guard_time_ms >= self.slot_duration_ms {
            return Err(TdmaError::GuardExceedsSlot);
        }
        if self.frame_slots == 0 {
            return Err(TdmaError::EmptyFrame);
        }
        Ok(())
    }

    /// Returns the total duration of one superframe in milliseconds.
    pub fn frame_duration_ms(&self) -> u64 {
        self.slot_duration_ms * self.frame_slots as u64
    }
}

/// Deterministic TDMA slot scheduler mapping nodes to superframe slots.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct TdmaScheduler {
    config: TdmaConfig,
    owners: Vec<Option<u32>>,
}

impl TdmaScheduler {
    /// Creates a new scheduler with all slots initially unassigned.
    pub fn new(config: TdmaConfig) -> Result<Self, TdmaError> {
        config.validate()?;
        Ok(Self {
            owners: vec![None; config.frame_slots],
            config,
        })
    }

    /// Assigns a node ID to the given slot index.
    pub fn assign_slot(&mut self, slot: usize, node_id: u32) -> Result<(), TdmaError> {
        let entry = self
            .owners
            .get_mut(slot)
            .ok_or(TdmaError::SlotOutOfBounds)?;
        *entry = Some(node_id);
        Ok(())
    }

    /// Returns the slot index active at `now_ms`.
    pub fn slot_at(&self, now_ms: u64) -> usize {
        ((now_ms / self.config.slot_duration_ms) % self.config.frame_slots as u64) as usize
    }

    /// Returns true if `now_ms` falls within the active TX window (outside guard time).
    pub fn in_tx_window(&self, now_ms: u64) -> bool {
        let offset = now_ms % self.config.slot_duration_ms;
        offset < (self.config.slot_duration_ms - self.config.guard_time_ms)
    }

    /// Returns true if `node_id` owns the current slot and is inside the TX window.
    pub fn can_transmit(&self, now_ms: u64, node_id: u32) -> bool {
        let slot = self.slot_at(now_ms);
        self.owners[slot] == Some(node_id) && self.in_tx_window(now_ms)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn config_validation_rejects_invalid_params() {
        let zero_slot = TdmaConfig {
            slot_duration_ms: 0,
            guard_time_ms: 0,
            frame_slots: 4,
        };
        assert_eq!(zero_slot.validate(), Err(TdmaError::InvalidSlotDuration));

        let bad_guard = TdmaConfig {
            slot_duration_ms: 10,
            guard_time_ms: 10,
            frame_slots: 4,
        };
        assert_eq!(bad_guard.validate(), Err(TdmaError::GuardExceedsSlot));

        let empty = TdmaConfig {
            slot_duration_ms: 10,
            guard_time_ms: 2,
            frame_slots: 0,
        };
        assert_eq!(empty.validate(), Err(TdmaError::EmptyFrame));
    }

    #[test]
    fn scheduler_enforces_slot_ownership_and_guard_window() {
        let cfg = TdmaConfig {
            slot_duration_ms: 100,
            guard_time_ms: 10,
            frame_slots: 4,
        };
        assert_eq!(cfg.frame_duration_ms(), 400);

        let mut sched = TdmaScheduler::new(cfg).unwrap();
        sched.assign_slot(0, 7).unwrap();
        sched.assign_slot(2, 9).unwrap();
        assert_eq!(sched.assign_slot(4, 1), Err(TdmaError::SlotOutOfBounds));

        assert!(sched.can_transmit(50, 7));
        assert!(!sched.can_transmit(95, 7));
        assert!(!sched.can_transmit(50, 9));
        assert!(sched.can_transmit(650, 9));
    }

    #[test]
    fn slot_at_remains_consistent_past_u32_slot_counter() {
        let cfg = TdmaConfig {
            slot_duration_ms: 10,
            guard_time_ms: 2,
            frame_slots: 10,
        };
        let mut sched = TdmaScheduler::new(cfg).unwrap();
        for i in 0..10 {
            sched.assign_slot(i, 100 + i as u32).unwrap();
        }

        let epoch_ms = 1_796_644_800_000_u64; // 2026-12-07T12:00:00Z
        assert_eq!(sched.slot_at(epoch_ms), 0);
        assert!(sched.can_transmit(epoch_ms, 100));
        assert!(!sched.can_transmit(epoch_ms, 104));

        // Verify continuity across the 2^32 slot boundary (no jump on 32-bit usize).
        let base_slot = (1_u64 << 32) - 2;
        let expected = [4, 5, 6, 7];
        for (offset, &want) in expected.iter().enumerate() {
            let t = (base_slot + offset as u64) * cfg.slot_duration_ms;
            assert_eq!(sched.slot_at(t), want);
        }

        for &(slot_ms, frame_slots, want) in &[(20, 6, 0), (100, 5, 0), (400, 10, 0)] {
            let s = TdmaScheduler::new(TdmaConfig {
                slot_duration_ms: slot_ms,
                guard_time_ms: 2,
                frame_slots,
            })
            .unwrap();
            assert_eq!(s.slot_at(epoch_ms), want);
        }
    }
}
