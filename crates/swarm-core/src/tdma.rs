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
        let entry = self.owners.get_mut(slot).ok_or(TdmaError::SlotOutOfBounds)?;
        *entry = Some(node_id);
        Ok(())
    }

    /// Returns the slot index active at `now_ms`.
    pub fn slot_at(&self, now_ms: u64) -> usize {
        ((now_ms / self.config.slot_duration_ms) as usize) % self.config.frame_slots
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
