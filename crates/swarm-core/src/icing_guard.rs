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

/// Telemetry snapshot consumed by the airframe icing and pitot guard.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct IcingSample {
    pub timestamp_s: f64,
    pub oat_c: f64,
    pub dew_point_c: f64,
    pub expected_thrust_n: f64,
    pub measured_thrust_n: f64,
    pub pitot_airspeed_mps: f64,
    pub groundspeed_mps: f64,
    pub headwind_mps: f64,
}

/// Evaluation output from a single icing and pitot guard step.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct IcingAssessment {
    pub risk: IcingRiskLevel,
    pub pitot_status: PitotStatus,
    pub action: IcingAction,
    pub dew_point_spread_c: f64,
    pub thrust_drop_ratio: f64,
    pub pitot_residual_mps: f64,
    pub should_descend: bool,
    pub should_rth: bool,
}

/// Threshold and filtering parameters for icing and pitot blockage detection.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct IcingGuardConfig {
    pub icing_oat_max_c: f64,
    pub icing_oat_min_c: f64,
    pub dew_spread_moderate_c: f64,
    pub dew_spread_severe_c: f64,
    pub warn_thrust_drop_ratio: f64,
    pub severe_thrust_drop_ratio: f64,
    pub min_flight_speed_mps: f64,
    pub pitot_degraded_residual_mps: f64,
    pub pitot_blocked_residual_mps: f64,
    pub pitot_stuck_zero_mps: f64,
    pub min_dt_s: f64,
    pub thrust_ema_alpha: f64,
    pub sustained_samples: u32,
}
