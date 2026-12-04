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
