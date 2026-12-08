//! Airframe icing risk, thrust-efficiency loss, and pitot blockage guard.

/// Errors returned by icing guard configuration and telemetry validation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum IcingGuardError {
    InvalidConfig(&'static str),
    NonFiniteInput,
    InvalidThrustInput,
    InvalidAirspeedInput,
    NonMonotonicTime,
    SampleTooSoon,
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
            self.icing_oat_max_c,
            self.icing_oat_min_c,
            self.dew_spread_moderate_c,
            self.dew_spread_severe_c,
            self.warn_thrust_drop_ratio,
            self.severe_thrust_drop_ratio,
            self.min_flight_speed_mps,
            self.pitot_degraded_residual_mps,
            self.pitot_blocked_residual_mps,
            self.pitot_stuck_zero_mps,
            self.min_dt_s,
            self.thrust_ema_alpha,
        ];
        if f.iter().any(|v| !v.is_finite()) {
            return Err(IcingGuardError::InvalidConfig(
                "config fields must be finite",
            ));
        }
        if self.icing_oat_min_c >= self.icing_oat_max_c
            || self.dew_spread_severe_c <= 0.0
            || self.dew_spread_moderate_c <= self.dew_spread_severe_c
            || self.warn_thrust_drop_ratio <= 0.0
            || self.severe_thrust_drop_ratio <= self.warn_thrust_drop_ratio
            || self.severe_thrust_drop_ratio > 1.0
            || self.min_flight_speed_mps <= 0.0
            || self.pitot_degraded_residual_mps <= 0.0
            || self.pitot_blocked_residual_mps <= self.pitot_degraded_residual_mps
            || self.pitot_stuck_zero_mps < 0.0
            || self.min_dt_s <= 0.0
            || self.thrust_ema_alpha <= 0.0
            || self.thrust_ema_alpha > 1.0
            || self.sustained_samples == 0
        {
            return Err(IcingGuardError::InvalidConfig(
                "invalid icing guard threshold",
            ));
        }
        Ok(())
    }
}

/// Computes the temperature-dewpoint spread (C), clamped at zero for saturated air.
pub fn compute_dew_point_spread_c(oat_c: f64, dew_point_c: f64) -> Result<f64, IcingGuardError> {
    if !oat_c.is_finite() || !dew_point_c.is_finite() {
        return Err(IcingGuardError::NonFiniteInput);
    }
    Ok((oat_c - dew_point_c).max(0.0))
}

/// Classifies atmospheric airframe icing risk from OAT and dew-point spread.
pub fn classify_icing_risk(
    oat_c: f64,
    dew_point_c: f64,
    cfg: &IcingGuardConfig,
) -> Result<IcingRiskLevel, IcingGuardError> {
    let spread = compute_dew_point_spread_c(oat_c, dew_point_c)?;
    if oat_c > cfg.icing_oat_max_c {
        return Ok(IcingRiskLevel::None);
    }
    if oat_c < cfg.icing_oat_min_c {
        return Ok(if spread <= cfg.dew_spread_severe_c {
            IcingRiskLevel::Low
        } else {
            IcingRiskLevel::None
        });
    }
    if spread <= cfg.dew_spread_severe_c {
        Ok(IcingRiskLevel::Severe)
    } else if spread <= cfg.dew_spread_moderate_c {
        Ok(IcingRiskLevel::Moderate)
    } else {
        Ok(IcingRiskLevel::Low)
    }
}

/// Computes fractional thrust-efficiency loss in `[0.0, 1.0]`.
pub fn compute_thrust_efficiency_drop(
    expected_thrust_n: f64,
    measured_thrust_n: f64,
) -> Result<f64, IcingGuardError> {
    if !expected_thrust_n.is_finite() || !measured_thrust_n.is_finite() {
        return Err(IcingGuardError::NonFiniteInput);
    }
    if expected_thrust_n <= 0.0 || measured_thrust_n < 0.0 {
        return Err(IcingGuardError::InvalidThrustInput);
    }
    Ok((1.0 - (measured_thrust_n / expected_thrust_n)).clamp(0.0, 1.0))
}

/// Computes absolute residual (m/s) between pitot airspeed and wind-adjusted groundspeed.
pub fn compute_pitot_residual_mps(
    pitot_airspeed_mps: f64,
    groundspeed_mps: f64,
    headwind_mps: f64,
) -> Result<f64, IcingGuardError> {
    if !pitot_airspeed_mps.is_finite() || !groundspeed_mps.is_finite() || !headwind_mps.is_finite()
    {
        return Err(IcingGuardError::NonFiniteInput);
    }
    if pitot_airspeed_mps < 0.0 || groundspeed_mps < 0.0 {
        return Err(IcingGuardError::InvalidAirspeedInput);
    }
    Ok((pitot_airspeed_mps - (groundspeed_mps + headwind_mps).max(0.0)).abs())
}

/// Classifies pitot tube health from residual and stuck-zero blockage checks.
pub fn classify_pitot_status(
    pitot_airspeed_mps: f64,
    groundspeed_mps: f64,
    headwind_mps: f64,
    cfg: &IcingGuardConfig,
) -> Result<PitotStatus, IcingGuardError> {
    let residual = compute_pitot_residual_mps(pitot_airspeed_mps, groundspeed_mps, headwind_mps)?;
    let expected = (groundspeed_mps + headwind_mps).max(0.0);
    if (expected >= cfg.min_flight_speed_mps && pitot_airspeed_mps <= cfg.pitot_stuck_zero_mps)
        || residual >= cfg.pitot_blocked_residual_mps
    {
        return Ok(PitotStatus::Blocked);
    }
    if residual >= cfg.pitot_degraded_residual_mps {
        return Ok(PitotStatus::Degraded);
    }
    Ok(PitotStatus::Nominal)
}

/// Recommends a graduated icing and pitot mitigation action from current indicators.
pub fn recommend_icing_action(
    risk: IcingRiskLevel,
    pitot: PitotStatus,
    thrust_drop_ratio: f64,
    sustained_icing: bool,
    sustained_pitot: bool,
    cfg: &IcingGuardConfig,
) -> IcingAction {
    let severe_thrust = thrust_drop_ratio >= cfg.severe_thrust_drop_ratio;
    let warn_thrust = thrust_drop_ratio >= cfg.warn_thrust_drop_ratio;
    if pitot == PitotStatus::Blocked && sustained_pitot {
        return if risk >= IcingRiskLevel::Moderate || warn_thrust {
            IcingAction::EmergencyDescendAndRth
        } else {
            IcingAction::ReturnToHome
        };
    }
    if risk == IcingRiskLevel::Severe && severe_thrust && sustained_icing {
        return IcingAction::EmergencyDescendAndRth;
    }
    if (risk >= IcingRiskLevel::Moderate && warn_thrust)
        || (risk == IcingRiskLevel::Severe && sustained_icing)
    {
        return IcingAction::DescendToWarmerAir;
    }
    if pitot == PitotStatus::Degraded
        || pitot == PitotStatus::Blocked
        || risk >= IcingRiskLevel::Moderate
        || warn_thrust
    {
        return IcingAction::AntiIceAndMonitor;
    }
    IcingAction::Continue
}

/// Stateful airframe icing and pitot blockage monitor across consecutive telemetry samples.
#[derive(Debug, Clone)]
pub struct IcingGuard {
    config: IcingGuardConfig,
    last_timestamp_s: Option<f64>,
    ema_thrust_drop: Option<f64>,
    sustained_icing_count: u32,
    sustained_pitot_count: u32,
}

impl IcingGuard {
    /// Creates a new icing guard after validating `config`.
    pub fn new(config: IcingGuardConfig) -> Result<Self, IcingGuardError> {
        config.validate()?;
        Ok(Self {
            config,
            last_timestamp_s: None,
            ema_thrust_drop: None,
            sustained_icing_count: 0,
            sustained_pitot_count: 0,
        })
    }

    /// Resets filtered state and sustained fault counters.
    pub fn reset(&mut self) {
        *self = Self {
            config: self.config,
            last_timestamp_s: None,
            ema_thrust_drop: None,
            sustained_icing_count: 0,
            sustained_pitot_count: 0,
        };
    }

    /// Evaluates one telemetry snapshot and updates icing/pitot fault state.
    pub fn evaluate(&mut self, s: &IcingSample) -> Result<IcingAssessment, IcingGuardError> {
        if !s.timestamp_s.is_finite() {
            return Err(IcingGuardError::NonFiniteInput);
        }
        if let Some(previous) = self.last_timestamp_s {
            if s.timestamp_s <= previous {
                return Err(IcingGuardError::NonMonotonicTime);
            }
            if s.timestamp_s - previous < self.config.min_dt_s {
                return Err(IcingGuardError::SampleTooSoon);
            }
        }
        let dew_point_spread_c = compute_dew_point_spread_c(s.oat_c, s.dew_point_c)?;
        let risk = classify_icing_risk(s.oat_c, s.dew_point_c, &self.config)?;
        let raw_drop = compute_thrust_efficiency_drop(s.expected_thrust_n, s.measured_thrust_n)?;
        let pitot_residual_mps =
            compute_pitot_residual_mps(s.pitot_airspeed_mps, s.groundspeed_mps, s.headwind_mps)?;
        let pitot_status = classify_pitot_status(
            s.pitot_airspeed_mps,
            s.groundspeed_mps,
            s.headwind_mps,
            &self.config,
        )?;
        let a = self.config.thrust_ema_alpha;
        let thrust_drop_ratio = self
            .ema_thrust_drop
            .map_or(raw_drop, |p| a * raw_drop + (1.0 - a) * p);
        self.ema_thrust_drop = Some(thrust_drop_ratio);
        self.sustained_icing_count = if risk >= IcingRiskLevel::Moderate {
            self.sustained_icing_count.saturating_add(1)
        } else {
            0
        };
        self.sustained_pitot_count = if pitot_status == PitotStatus::Blocked {
            self.sustained_pitot_count.saturating_add(1)
        } else {
            0
        };
        let action = recommend_icing_action(
            risk,
            pitot_status,
            thrust_drop_ratio,
            self.sustained_icing_count >= self.config.sustained_samples,
            self.sustained_pitot_count >= self.config.sustained_samples,
            &self.config,
        );
        self.last_timestamp_s = Some(s.timestamp_s);
        let should_descend = matches!(
            action,
            IcingAction::DescendToWarmerAir | IcingAction::EmergencyDescendAndRth
        );
        let should_rth = matches!(
            action,
            IcingAction::ReturnToHome | IcingAction::EmergencyDescendAndRth
        );
        Ok(IcingAssessment {
            risk,
            pitot_status,
            action,
            dew_point_spread_c,
            thrust_drop_ratio,
            pitot_residual_mps,
            should_descend,
            should_rth,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn nominal_sample(t: f64) -> IcingSample {
        IcingSample {
            timestamp_s: t,
            oat_c: 12.0,
            dew_point_c: 2.0,
            expected_thrust_n: 20.0,
            measured_thrust_n: 20.0,
            pitot_airspeed_mps: 18.0,
            groundspeed_mps: 15.0,
            headwind_mps: 3.0,
        }
    }

    #[test]
    fn test_config_validation_rejects_invalid_thresholds() {
        assert!(IcingGuardConfig::default().validate().is_ok());
        let bad_oat = IcingGuardConfig {
            icing_oat_min_c: 5.0,
            ..Default::default()
        };
        assert!(matches!(
            bad_oat.validate(),
            Err(IcingGuardError::InvalidConfig(_))
        ));
        let bad_alpha = IcingGuardConfig {
            thrust_ema_alpha: 0.0,
            ..Default::default()
        };
        assert!(matches!(
            bad_alpha.validate(),
            Err(IcingGuardError::InvalidConfig(_))
        ));
    }

    #[test]
    fn test_oat_dew_point_icing_risk_classification() {
        let cfg = IcingGuardConfig::default();
        assert_eq!(
            classify_icing_risk(8.0, 7.5, &cfg).unwrap(),
            IcingRiskLevel::None
        );
        assert_eq!(
            classify_icing_risk(-2.0, -10.0, &cfg).unwrap(),
            IcingRiskLevel::Low
        );
        assert_eq!(
            classify_icing_risk(-2.0, -5.0, &cfg).unwrap(),
            IcingRiskLevel::Moderate
        );
        assert_eq!(
            classify_icing_risk(-3.0, -3.8, &cfg).unwrap(),
            IcingRiskLevel::Severe
        );
        assert_eq!(
            classify_icing_risk(-30.0, -30.5, &cfg).unwrap(),
            IcingRiskLevel::Low
        );
    }

    #[test]
    fn test_thrust_efficiency_drop_and_validation() {
        let drop = compute_thrust_efficiency_drop(20.0, 14.0).unwrap();
        assert!((drop - 0.30).abs() < 1e-9);
        assert_eq!(compute_thrust_efficiency_drop(20.0, 22.0).unwrap(), 0.0);
        assert_eq!(
            compute_thrust_efficiency_drop(0.0, 10.0),
            Err(IcingGuardError::InvalidThrustInput)
        );
        assert_eq!(
            compute_thrust_efficiency_drop(f64::NAN, 10.0),
            Err(IcingGuardError::NonFiniteInput)
        );
    }

    #[test]
    fn test_pitot_residual_and_stuck_zero_blockage() {
        let cfg = IcingGuardConfig::default();
        assert_eq!(
            classify_pitot_status(17.5, 15.0, 2.0, &cfg).unwrap(),
            PitotStatus::Nominal
        );
        assert_eq!(
            classify_pitot_status(12.5, 15.0, 2.0, &cfg).unwrap(),
            PitotStatus::Degraded
        );
        assert_eq!(
            classify_pitot_status(8.0, 15.0, 2.0, &cfg).unwrap(),
            PitotStatus::Blocked
        );
        assert_eq!(
            classify_pitot_status(0.4, 10.0, 0.0, &cfg).unwrap(),
            PitotStatus::Blocked
        );
        assert_eq!(
            compute_pitot_residual_mps(-1.0, 10.0, 0.0),
            Err(IcingGuardError::InvalidAirspeedInput)
        );
    }

    #[test]
    fn early_samples_do_not_change_the_next_assessment() {
        let cfg = IcingGuardConfig {
            min_dt_s: 1.0,
            ..Default::default()
        };
        let mut guard = IcingGuard::new(cfg).unwrap();
        let mut control = IcingGuard::new(cfg).unwrap();
        let first = nominal_sample(10.0);
        guard.evaluate(&first).unwrap();
        control.evaluate(&first).unwrap();
        let mut early = nominal_sample(10.5);
        early.measured_thrust_n = 1.0;
        early.pitot_airspeed_mps = 0.0;
        assert_eq!(guard.evaluate(&early), Err(IcingGuardError::SampleTooSoon));
        let next = nominal_sample(11.0);
        assert_eq!(
            guard.evaluate(&next).unwrap(),
            control.evaluate(&next).unwrap()
        );
    }

    #[test]
    fn test_guard_sustained_icing_triggers_descend_and_rth() {
        let mut guard = IcingGuard::new(IcingGuardConfig::default()).unwrap();
        let ok = guard.evaluate(&nominal_sample(1.0)).unwrap();
        assert_eq!(ok.action, IcingAction::Continue);
        assert!(!ok.should_descend && !ok.should_rth);
        let mut icing = nominal_sample(2.0);
        icing.oat_c = -3.0;
        icing.dew_point_c = -3.5;
        icing.measured_thrust_n = 13.0;
        let first = guard.evaluate(&icing).unwrap();
        assert_eq!(first.action, IcingAction::DescendToWarmerAir);
        assert!(first.should_descend && !first.should_rth);
        icing.timestamp_s = 3.0;
        let _ = guard.evaluate(&icing).unwrap();
        icing.timestamp_s = 4.0;
        let sustained = guard.evaluate(&icing).unwrap();
        assert_eq!(sustained.action, IcingAction::EmergencyDescendAndRth);
        assert!(sustained.should_descend && sustained.should_rth);
    }

    #[test]
    fn test_guard_pitot_rth_non_monotonic_and_reset() {
        let mut guard = IcingGuard::new(IcingGuardConfig::default()).unwrap();
        let mut s = nominal_sample(1.0);
        s.pitot_airspeed_mps = 0.2;
        for step in 1..=3 {
            s.timestamp_s = step as f64;
            let res = guard.evaluate(&s).unwrap();
            if step == 3 {
                assert_eq!(res.action, IcingAction::ReturnToHome);
                assert!(!res.should_descend && res.should_rth);
            }
        }
        assert_eq!(guard.evaluate(&s), Err(IcingGuardError::NonMonotonicTime));
        guard.reset();
        assert!(guard.evaluate(&nominal_sample(1.0)).is_ok());
    }
}
