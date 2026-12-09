/// 4D UTM airspace corridor reservation and conflict-free time-slot allocator.

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CorridorSlot {
    pub corridor_id: u32,
    pub start_s: f64,
    pub end_s: f64,
    pub min_alt_m: f64,
    pub max_alt_m: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BookingConfig {
    pub min_sep_s: f64,
    pub min_alt_sep_m: f64,
}

impl Default for BookingConfig {
    fn default() -> Self {
        Self {
            min_sep_s: 5.0,
            min_alt_sep_m: 10.0,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BookingError {
    InvalidInput,
    Conflict,
}

pub fn validate_slot(slot: &CorridorSlot) -> Result<(), BookingError> {
    let vals = [slot.start_s, slot.end_s, slot.min_alt_m, slot.max_alt_m];
    if vals.iter().any(|v| !v.is_finite()) {
        return Err(BookingError::InvalidInput);
    }
    if slot.end_s <= slot.start_s || slot.max_alt_m <= slot.min_alt_m {
        return Err(BookingError::InvalidInput);
    }
    Ok(())
}
