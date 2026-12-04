//! Payload management, mass budget validation, and release state machine.

/// Errors returned by payload operations.
#[derive(Debug, Clone, PartialEq)]
pub enum PayloadError {
    Overweight { mass_kg: f64, max_kg: f64 },
    InvalidState { expected: &'static str, actual: PayloadState },
    InterlockFailed(&'static str),
    InvalidMass(f64),
    NoPayloadLoaded,
}

/// Lifecycle state of the payload release mechanism.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PayloadState {
    Empty,
    Locked,
    Armed,
    Releasing,
    Released,
    Fault,
}

/// Specification of a single cargo/payload item.
#[derive(Debug, Clone, PartialEq)]
pub struct PayloadSpec {
    pub id: u32,
    pub mass_kg: f64,
    pub fragile: bool,
}

/// Safety and capacity configuration for the payload bay.
#[derive(Debug, Clone, PartialEq)]
pub struct PayloadConfig {
    pub max_mass_kg: f64,
    pub min_release_alt_m: f64,
    pub max_release_alt_m: f64,
    pub max_release_speed_mps: f64,
}

impl Default for PayloadConfig {
    fn default() -> Self {
        Self {
            max_mass_kg: 5.0,
            min_release_alt_m: 1.5,
            max_release_alt_m: 50.0,
            max_release_speed_mps: 2.0,
        }
    }
}
