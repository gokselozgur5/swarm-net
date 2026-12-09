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

pub fn slots_conflict(a: &CorridorSlot, b: &CorridorSlot, cfg: &BookingConfig) -> bool {
    if a.corridor_id != b.corridor_id {
        return false;
    }
    let sep_t = cfg.min_sep_s.max(0.0);
    let sep_a = cfg.min_alt_sep_m.max(0.0);
    let time_overlap = a.start_s < b.end_s + sep_t && b.start_s < a.end_s + sep_t;
    let alt_overlap = a.min_alt_m < b.max_alt_m + sep_a && b.min_alt_m < a.max_alt_m + sep_a;
    time_overlap && alt_overlap
}

pub fn book_slot(
    existing: &mut Vec<CorridorSlot>,
    candidate: CorridorSlot,
    cfg: &BookingConfig,
) -> Result<(), BookingError> {
    validate_slot(&candidate)?;
    if !cfg.min_sep_s.is_finite() || !cfg.min_alt_sep_m.is_finite() {
        return Err(BookingError::InvalidInput);
    }
    if existing.iter().any(|s| slots_conflict(s, &candidate, cfg)) {
        return Err(BookingError::Conflict);
    }
    existing.push(candidate);
    Ok(())
}
