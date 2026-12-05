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

impl Default for IcingGuardConfig {
    fn default() -> Self {
        Self {
            icing_oat_max_c: 2.0,
            icing_oat_min_c: -25.0,
            dew_spread_moderate_c: 4.0,
            dew_spread_severe_c: 1.5,
            warn_thrust_drop_ratio: 0.12,
            severe_thrust_drop_ratio: 0.25,
            min_flight_speed_mps: 6.0,
            pitot_degraded_residual_mps: 3.0,
            pitot_blocked_residual_mps: 7.0,
            pitot_stuck_zero_mps: 1.0,
            min_dt_s: 0.05,
            thrust_ema_alpha: 0.40,
            sustained_samples: 3,
        }
    }
}

impl IcingGuardConfig {
    /// Validates threshold ordering, positivity, and EMA filter bounds.
    pub fn validate(&self) -> Result<(), IcingGuardError> {
        let f = [
            self.icing_oat_max_c, self.icing_oat_min_c, self.dew_spread_moderate_c,
            self.dew_spread_severe_c, self.warn_thrust_drop_ratio, self.severe_thrust_drop_ratio,
            self.min_flight_speed_mps, self.pitot_degraded_residual_mps,
            self.pitot_blocked_residual_mps, self.pitot_stuck_zero_mps,
            self.min_dt_s, self.thrust_ema_alpha,
        ];
        if f.iter().any(|v| !v.is_finite()) {
            return Err(IcingGuardError::InvalidConfig("config fields must be finite"));
        }
        if self.icing_oat_min_c >= self.icing_oat_max_c
            || self.dew_spread_severe_c <= 0.0 || self.dew_spread_moderate_c <= self.dew_spread_severe_c
            || self.warn_thrust_drop_ratio <= 0.0 || self.severe_thrust_drop_ratio <= self.warn_thrust_drop_ratio
            || self.severe_thrust_drop_ratio > 1.0 || self.min_flight_speed_mps <= 0.0
            || self.pitot_degraded_residual_mps <= 0.0
            || self.pitot_blocked_residual_mps <= self.pitot_degraded_residual_mps
            || self.pitot_stuck_zero_mps < 0.0 || self.min_dt_s <= 0.0
            || self.thrust_ema_alpha <= 0.0 || self.thrust_ema_alpha > 1.0
            || self.sustained_samples == 0
        {
            return Err(IcingGuardError::InvalidConfig("invalid icing guard threshold"));
        }
        Ok(())
    }
}
