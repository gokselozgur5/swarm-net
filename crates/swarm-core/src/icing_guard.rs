//! Airframe icing risk, thrust-efficiency loss, and pitot blockage guard.

/// Errors returned by icing guard configuration and telemetry validation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum IcingGuardError {
    InvalidConfig(&'static str),
    NonFiniteInput,
    InvalidThrustInput,
    InvalidAirspeedInput,
    NonMonotonicTime,
}

/// Atmospheric airframe icing risk classified from OAT and dew-point spread.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum IcingRiskLevel {
    None,
    Low,
    Moderate,
    Severe,
}

/// Pitot-static airspeed probe health derived from groundspeed residual.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum PitotStatus {
    Nominal,
    Degraded,
    Blocked,
}

/// Protective flight action recommended by the icing and pitot guard.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum IcingAction {
    Continue,
    AntiIceAndMonitor,
    DescendToWarmerAir,
    ReturnToHome,
    EmergencyDescendAndRth,
}
