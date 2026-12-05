//! RF link budget, Fresnel zone clearance, and thermal noise primitives.

use std::f64::consts::PI;

/// Speed of light in vacuum in meters per second.
pub const SPEED_OF_LIGHT_MPS: f64 = 299_792_458.0;
/// Exact SI Boltzmann constant in Joules per Kelvin.
pub const BOLTZMANN_J_PER_K: f64 = 1.380_649e-23;
/// IEEE standard reference noise temperature in Kelvin.
pub const DEFAULT_TEMP_K: f64 = 290.0;
/// Standard minimum first-Fresnel clearance ratio (60%).
pub const DEFAULT_FRESNEL_CLEARANCE_RATIO: f64 = 0.60;

/// Errors returned by RF link budget and Fresnel clearance routines.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LinkBudgetError {
    NonFiniteInput,
    InvalidDistance,
    InvalidFrequency,
    InvalidBandwidth,
    InvalidTemperature,
    InvalidFresnelZone,
    InvalidConfig(&'static str),
}

/// Overall operational viability classification for an RF link.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LinkStatus {
    Nominal,
    Marginal,
    Obstructed,
    Unviable,
}

/// First-Fresnel zone clearance evaluation at an obstacle offset.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FresnelAssessment {
    pub zone_n: u8,
    pub radius_m: f64,
    pub required_clearance_m: f64,
    pub actual_clearance_m: f64,
    pub clearance_ratio: f64,
    pub passes_60_percent: bool,
}
