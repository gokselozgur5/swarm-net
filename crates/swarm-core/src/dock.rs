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
    AlreadyDocked,
    SlotEmpty,
    InvalidTransition,
    StationInFault,
    InvalidStateOfCharge,
}

/// A single physical docking pad within a station.
#[derive(Debug, Clone, PartialEq)]
pub struct DockSlot {
    pub slot_id: u8,
    pub state: DockState,
    pub occupant_id: Option<u32>,
    pub soc_pct: f32,
}

/// Multi-slot autonomous docking and charging station.
#[derive(Debug, Clone)]
pub struct DockStation {
    pub slots: Vec<DockSlot>,
    pub charge_rate_pct_per_sec: f32,
}

impl DockStation {
    /// Creates a new station with `num_slots` idle pads.
    pub fn new(num_slots: u8, charge_rate_pct_per_sec: f32) -> Self {
        let slots = (0..num_slots)
            .map(|slot_id| DockSlot {
                slot_id,
                state: DockState::Idle,
                occupant_id: None,
                soc_pct: 0.0,
            })
            .collect();
        Self {
            slots,
            charge_rate_pct_per_sec: charge_rate_pct_per_sec.max(0.0),
        }
    }

    /// Reserves the first idle slot for `drone_id` in `Approach` state.
    pub fn request_dock(&mut self, drone_id: u32) -> Result<u8, DockError> {
        if self
            .slots
            .iter()
            .any(|slot| slot.occupant_id == Some(drone_id))
        {
            return Err(DockError::AlreadyDocked);
        }
        let slot = self
            .slots
            .iter_mut()
            .find(|s| s.state == DockState::Idle)
            .ok_or(DockError::SlotOccupied)?;
        slot.state = DockState::Approach;
        slot.occupant_id = Some(drone_id);
        Ok(slot.slot_id)
    }

    /// Confirms landing for an occupied slot in approach.
    pub fn confirm_landing(&mut self, slot_id: u8) -> Result<(), DockError> {
        let slot = self
            .slots
            .get_mut(slot_id as usize)
            .ok_or(DockError::SlotNotFound)?;
        if slot.state == DockState::Fault {
            return Err(DockError::StationInFault);
        }
        if slot.state != DockState::Approach || slot.occupant_id.is_none() {
            return Err(DockError::InvalidTransition);
        }
        slot.state = DockState::Landing;
        Ok(())
    }

    /// Transitions a landed slot to `Charging` with initial battery SoC.
    pub fn start_charging(&mut self, slot_id: u8, initial_soc_pct: f32) -> Result<(), DockError> {
        let slot = self
            .slots
            .get_mut(slot_id as usize)
            .ok_or(DockError::SlotNotFound)?;
        if slot.state == DockState::Fault {
            return Err(DockError::StationInFault);
        }
        if slot.occupant_id.is_none() {
            return Err(DockError::SlotEmpty);
        }
        if slot.state != DockState::Landing {
            return Err(DockError::InvalidTransition);
        }
        if !initial_soc_pct.is_finite() {
            return Err(DockError::InvalidStateOfCharge);
        }
        slot.state = DockState::Charging;
        slot.soc_pct = initial_soc_pct.clamp(0.0, 100.0);
        Ok(())
    }

    /// Advances charging for all active `Charging` slots by `dt_sec`.
    pub fn tick(&mut self, dt_sec: f32) {
        let delta = self.charge_rate_pct_per_sec * dt_sec.max(0.0);
        if !delta.is_finite() {
            return;
        }
        for slot in &mut self.slots {
            if slot.state == DockState::Charging {
                slot.soc_pct = (slot.soc_pct + delta).min(100.0);
            }
        }
    }

    /// Takes a pad out of service without releasing its occupant.
    pub fn set_fault(&mut self, slot_id: u8) -> Result<(), DockError> {
        let slot = self
            .slots
            .get_mut(slot_id as usize)
            .ok_or(DockError::SlotNotFound)?;
        slot.state = DockState::Fault;
        Ok(())
    }

    /// Returns an empty faulted pad to service after maintenance.
    pub fn clear_fault(&mut self, slot_id: u8) -> Result<(), DockError> {
        let slot = self
            .slots
            .get_mut(slot_id as usize)
            .ok_or(DockError::SlotNotFound)?;
        if slot.state != DockState::Fault || slot.occupant_id.is_some() {
            return Err(DockError::InvalidTransition);
        }
        slot.state = DockState::Idle;
        Ok(())
    }

    /// Releases the occupant while retaining any pad fault.
    pub fn release(&mut self, slot_id: u8) -> Result<u32, DockError> {
        let slot = self
            .slots
            .get_mut(slot_id as usize)
            .ok_or(DockError::SlotNotFound)?;
        let drone_id = slot.occupant_id.take().ok_or(DockError::SlotEmpty)?;
        if slot.state != DockState::Fault {
            slot.state = DockState::Idle;
        }
        slot.soc_pct = 0.0;
        Ok(drone_id)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dock_charge_and_release_lifecycle() {
        let mut station = DockStation::new(2, 5.0);
        let slot = station.request_dock(42).unwrap();
        assert_eq!(slot, 0);
        station.confirm_landing(slot).unwrap();
        station.start_charging(slot, 20.0).unwrap();
        station.tick(10.0);
        assert_eq!(station.slots[0].soc_pct, 70.0);
        assert_eq!(station.release(slot).unwrap(), 42);
        assert_eq!(station.slots[0].state, DockState::Idle);
    }

    #[test]
    fn rejects_invalid_initial_charge_without_changing_the_slot() {
        let mut station = DockStation::new(1, 1.0);
        let slot = station.request_dock(7).unwrap();
        station.confirm_landing(slot).unwrap();
        let original = station.slots[0].clone();
        for invalid in [f32::NAN, f32::NEG_INFINITY, f32::INFINITY] {
            assert!(station.start_charging(slot, invalid).is_err());
            assert_eq!(station.slots[0], original);
        }
    }

    #[test]
    fn invalid_charge_delta_preserves_the_last_reading() {
        let mut station = DockStation::new(1, 0.0);
        let slot = station.request_dock(7).unwrap();
        station.confirm_landing(slot).unwrap();
        station.start_charging(slot, 20.0).unwrap();
        for (rate, elapsed) in [(0.0, f32::INFINITY), (f32::INFINITY, 1.0)] {
            station.charge_rate_pct_per_sec = rate;
            station.tick(elapsed);
            assert_eq!(station.slots[0].soc_pct, 20.0);
        }
    }

    #[test]
    fn repeated_requests_cannot_claim_another_slot() {
        let mut station = DockStation::new(2, 1.0);
        assert_eq!(station.request_dock(7), Ok(0));
        assert_eq!(station.request_dock(7), Err(DockError::AlreadyDocked));
        station.confirm_landing(0).unwrap();
        station.start_charging(0, 40.0).unwrap();
        let before = station.slots.clone();
        assert_eq!(station.request_dock(7), Err(DockError::AlreadyDocked));
        assert_eq!(station.slots, before);
        assert_eq!(station.request_dock(8), Ok(1));
        station.release(0).unwrap();
        assert_eq!(station.request_dock(7), Ok(0));
    }

    #[test]
    fn charging_requires_landing_and_cannot_restart() {
        let mut station = DockStation::new(1, 1.0);
        let slot = station.request_dock(7).unwrap();
        assert_eq!(
            station.start_charging(slot, 10.0),
            Err(DockError::InvalidTransition)
        );
        station.confirm_landing(slot).unwrap();
        station.start_charging(slot, 80.0).unwrap();
        assert_eq!(
            station.start_charging(slot, 10.0),
            Err(DockError::InvalidTransition)
        );
        assert_eq!(station.slots[0].soc_pct, 80.0);
    }

    #[test]
    fn releasing_an_occupant_preserves_a_fault() {
        let mut station = DockStation::new(1, 1.0);
        let slot = station.request_dock(7).unwrap();
        station.set_fault(slot).unwrap();
        assert_eq!(station.clear_fault(slot), Err(DockError::InvalidTransition));
        assert_eq!(station.release(slot), Ok(7));
        assert_eq!(station.slots[0].state, DockState::Fault);
        assert_eq!(station.request_dock(8), Err(DockError::SlotOccupied));
        station.clear_fault(slot).unwrap();
        assert_eq!(station.request_dock(8), Ok(slot));
    }

    #[test]
    fn dock_returns_error_when_full_or_empty() {
        let mut station = DockStation::new(1, 1.0);
        assert_eq!(station.release(0), Err(DockError::SlotEmpty));
        station.request_dock(1).unwrap();
        assert_eq!(station.request_dock(2), Err(DockError::SlotOccupied));
        assert_eq!(
            station.start_charging(9, 50.0),
            Err(DockError::SlotNotFound)
        );
    }
}
