//! Autonomous docking and charging station primitive.

/// Operational state of a docking slot.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DockState {
    Idle,
    Approach,
    Landing,
    Charging,
    Fault,
}

/// Errors returned by docking station operations.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DockError {
    SlotNotFound,
    SlotOccupied,
    SlotEmpty,
    InvalidTransition,
    StationInFault,
}

/// A single physical docking pad within a station.
#[derive(Debug, Clone, PartialEq)]
pub struct DockSlot {
    pub slot_id: u8,
    pub state: DockState,
    pub occupant_id: Option<u32>,
    pub soc_pct: f32,
}
