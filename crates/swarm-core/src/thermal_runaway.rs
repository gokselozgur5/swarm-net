//! LiPo battery thermal runaway guard, cell imbalance, and dT/dt slope monitor.

/// Errors returned by thermal runaway configuration and sample validation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ThermalRunawayError {
    InvalidConfig(&'static str),
    NonFiniteInput,
    EmptyCells,
    InvalidCellVoltage,
    NonPositiveDt,
    NonMonotonicTime,
}

/// Severity stage of the LiPo thermal runaway monitor.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum RunawayStage {
    Nominal,
    Watch,
    EarlyWarning,
    EmergencyLand,
}

/// Protective flight action recommended by the thermal runaway guard.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GuardAction {
    Continue,
    DeratePower,
    ReturnToHome,
    EmergencyLandNow,
}

/// Summary of per-cell voltage spread across a LiPo pack.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CellImbalanceReport {
    pub min_v: f64,
    pub max_v: f64,
    pub spread_v: f64,
    pub mean_v: f64,
    pub weakest_cell: usize,
}

/// Evaluation output from a single thermal runaway guard update.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RunawayAssessment {
    pub stage: RunawayStage,
    pub action: GuardAction,
    pub temp_c: f64,
    pub slope_c_per_s: f64,
    pub imbalance: CellImbalanceReport,
    pub emergency_land: bool,
}

/// Threshold and filtering parameters for LiPo thermal runaway detection.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ThermalRunawayConfig {
    pub warn_cell_imbalance_v: f64,
    pub critical_cell_imbalance_v: f64,
    pub min_cell_voltage_v: f64,
    pub warn_slope_c_per_s: f64,
    pub critical_slope_c_per_s: f64,
    pub warn_temp_c: f64,
    pub critical_temp_c: f64,
    pub min_dt_s: f64,
    pub slope_ema_alpha: f64,
    pub sustained_warning_samples: u32,
}

impl Default for ThermalRunawayConfig {
    fn default() -> Self {
        Self {
            warn_cell_imbalance_v: 0.08,
            critical_cell_imbalance_v: 0.20,
            min_cell_voltage_v: 3.20,
            warn_slope_c_per_s: 0.15,
            critical_slope_c_per_s: 0.50,
            warn_temp_c: 55.0,
            critical_temp_c: 70.0,
            min_dt_s: 0.05,
            slope_ema_alpha: 0.40,
            sustained_warning_samples: 3,
        }
    }
}

impl ThermalRunawayConfig {
    /// Validates threshold ordering, positivity, and EMA filter bounds.
    pub fn validate(&self) -> Result<(), ThermalRunawayError> {
        let fields = [
            self.warn_cell_imbalance_v,
            self.critical_cell_imbalance_v,
            self.min_cell_voltage_v,
            self.warn_slope_c_per_s,
            self.critical_slope_c_per_s,
            self.warn_temp_c,
            self.critical_temp_c,
            self.min_dt_s,
            self.slope_ema_alpha,
        ];
        if fields.iter().any(|v| !v.is_finite()) {
            return Err(ThermalRunawayError::InvalidConfig(
                "config fields must be finite",
            ));
        }
        if self.warn_cell_imbalance_v <= 0.0
            || self.critical_cell_imbalance_v <= self.warn_cell_imbalance_v
        {
            return Err(ThermalRunawayError::InvalidConfig(
                "invalid cell imbalance thresholds",
            ));
        }
        if self.min_cell_voltage_v <= 0.0 || self.min_dt_s <= 0.0 {
            return Err(ThermalRunawayError::InvalidConfig(
                "voltage and min_dt_s must be positive",
            ));
        }
        if self.warn_slope_c_per_s <= 0.0
            || self.critical_slope_c_per_s <= self.warn_slope_c_per_s
            || self.critical_temp_c <= self.warn_temp_c
        {
            return Err(ThermalRunawayError::InvalidConfig(
                "critical thresholds must exceed warn",
            ));
        }
        if self.slope_ema_alpha <= 0.0
            || self.slope_ema_alpha > 1.0
            || self.sustained_warning_samples == 0
        {
            return Err(ThermalRunawayError::InvalidConfig(
                "invalid EMA alpha or sample count",
            ));
        }
        Ok(())
    }
}

/// Computes LiPo per-cell voltage spread, mean, and weakest cell index.
pub fn compute_cell_imbalance(
    cell_voltages_v: &[f64],
) -> Result<CellImbalanceReport, ThermalRunawayError> {
    if cell_voltages_v.is_empty() {
        return Err(ThermalRunawayError::EmptyCells);
    }
    let mut min_v = f64::INFINITY;
    let mut max_v = f64::NEG_INFINITY;
    let mut sum_v = 0.0;
    let mut weakest_cell = 0;
    for (idx, &v) in cell_voltages_v.iter().enumerate() {
        if !v.is_finite() {
            return Err(ThermalRunawayError::NonFiniteInput);
        }
        if v <= 0.0 {
            return Err(ThermalRunawayError::InvalidCellVoltage);
        }
        if v < min_v {
            min_v = v;
            weakest_cell = idx;
        }
        if v > max_v {
            max_v = v;
        }
        sum_v += v;
    }
    let count = cell_voltages_v.len() as f64;
    Ok(CellImbalanceReport {
        min_v,
        max_v,
        spread_v: max_v - min_v,
        mean_v: sum_v / count,
        weakest_cell,
    })
}

/// Computes instantaneous thermal slope dT/dt in Celsius per second.
pub fn compute_thermal_slope(
    prev_temp_c: f64,
    curr_temp_c: f64,
    dt_s: f64,
) -> Result<f64, ThermalRunawayError> {
    if !prev_temp_c.is_finite() || !curr_temp_c.is_finite() || !dt_s.is_finite() {
        return Err(ThermalRunawayError::NonFiniteInput);
    }
    if dt_s <= 0.0 {
        return Err(ThermalRunawayError::NonPositiveDt);
    }
    Ok((curr_temp_c - prev_temp_c) / dt_s)
}

/// Classifies instantaneous thermal runaway stage from temperature, slope, and cell spread.
pub fn classify_runaway_stage(
    temp_c: f64,
    slope_c_per_s: f64,
    imbalance: &CellImbalanceReport,
    cfg: &ThermalRunawayConfig,
) -> Result<RunawayStage, ThermalRunawayError> {
    cfg.validate()?;
    if !temp_c.is_finite()
        || !slope_c_per_s.is_finite()
        || !imbalance.min_v.is_finite()
        || !imbalance.spread_v.is_finite()
    {
        return Err(ThermalRunawayError::NonFiniteInput);
    }
    let cell_collapse =
        imbalance.min_v <= cfg.min_cell_voltage_v && slope_c_per_s >= cfg.warn_slope_c_per_s;
    if temp_c >= cfg.critical_temp_c
        || slope_c_per_s >= cfg.critical_slope_c_per_s
        || imbalance.spread_v >= cfg.critical_cell_imbalance_v
        || cell_collapse
    {
        return Ok(RunawayStage::EmergencyLand);
    }
    if temp_c >= cfg.warn_temp_c || slope_c_per_s >= cfg.warn_slope_c_per_s {
        return Ok(RunawayStage::EarlyWarning);
    }
    if imbalance.spread_v >= cfg.warn_cell_imbalance_v || imbalance.min_v <= cfg.min_cell_voltage_v
    {
        return Ok(RunawayStage::Watch);
    }
    Ok(RunawayStage::Nominal)
}

/// Maps a [`RunawayStage`] to the required protective [`GuardAction`].
pub fn action_for_stage(stage: RunawayStage) -> GuardAction {
    match stage {
        RunawayStage::Nominal => GuardAction::Continue,
        RunawayStage::Watch => GuardAction::DeratePower,
        RunawayStage::EarlyWarning => GuardAction::ReturnToHome,
        RunawayStage::EmergencyLand => GuardAction::EmergencyLandNow,
    }
}

/// Stateful LiPo thermal runaway monitor with EMA slope filtering and emergency latching.
#[derive(Debug, Clone)]
pub struct ThermalRunawayGuard {
    config: ThermalRunawayConfig,
    prev_sample: Option<(f64, f64)>,
    last_accepted_s: Option<f64>,
    filtered_slope_c_per_s: f64,
    warning_streak: u32,
    latched_emergency: bool,
}

impl ThermalRunawayGuard {
    /// Creates a new thermal runaway guard after validating configuration bounds.
    pub fn new(config: ThermalRunawayConfig) -> Result<Self, ThermalRunawayError> {
        config.validate()?;
        Ok(Self {
            config,
            prev_sample: None,
            last_accepted_s: None,
            filtered_slope_c_per_s: 0.0,
            warning_streak: 0,
            latched_emergency: false,
        })
    }

    /// Clears sample history, warning streak, and latched emergency state.
    pub fn reset(&mut self) {
        self.prev_sample = None;
        self.last_accepted_s = None;
        self.filtered_slope_c_per_s = 0.0;
        self.warning_streak = 0;
        self.latched_emergency = false;
    }

    /// Returns whether the guard has latched an emergency landing condition.
    pub fn is_emergency_latched(&self) -> bool {
        self.latched_emergency
    }

    /// Returns the latest EMA-filtered thermal slope in Celsius per second.
    pub fn filtered_slope_c_per_s(&self) -> f64 {
        self.filtered_slope_c_per_s
    }
}

impl ThermalRunawayGuard {
    fn update_slope(&mut self, timestamp_s: f64, temp_c: f64) -> Result<(), ThermalRunawayError> {
        let Some((prev_ts, prev_temp)) = self.prev_sample else {
            self.prev_sample = Some((timestamp_s, temp_c));
            return Ok(());
        };
        if timestamp_s <= prev_ts {
            return Err(ThermalRunawayError::NonMonotonicTime);
        }
        let dt_s = timestamp_s - prev_ts;
        if dt_s >= self.config.min_dt_s {
            let inst = compute_thermal_slope(prev_temp, temp_c, dt_s)?;
            let a = if self.config.slope_ema_alpha >= 1.0 {
                1.0
            } else {
                1.0 - (1.0 - self.config.slope_ema_alpha).powf(dt_s)
            };
            self.filtered_slope_c_per_s = a * inst + (1.0 - a) * self.filtered_slope_c_per_s;
            self.prev_sample = Some((timestamp_s, temp_c));
        }
        Ok(())
    }

    /// Evaluates a new telemetry sample and updates the latched emergency guard.
    pub fn update(
        &mut self,
        timestamp_s: f64,
        temp_c: f64,
        cell_voltages_v: &[f64],
    ) -> Result<RunawayAssessment, ThermalRunawayError> {
        if !timestamp_s.is_finite() || !temp_c.is_finite() {
            return Err(ThermalRunawayError::NonFiniteInput);
        }
        let imbalance = compute_cell_imbalance(cell_voltages_v)?;
        if self.last_accepted_s.is_some_and(|prev| timestamp_s <= prev) {
            return Err(ThermalRunawayError::NonMonotonicTime);
        }
        self.update_slope(timestamp_s, temp_c)?;
        self.last_accepted_s = Some(timestamp_s);
        let mut stage = classify_runaway_stage(
            temp_c,
            self.filtered_slope_c_per_s,
            &imbalance,
            &self.config,
        )?;
        let hard_emergency = temp_c >= self.config.critical_temp_c
            || imbalance.spread_v >= self.config.critical_cell_imbalance_v
            || (imbalance.min_v <= self.config.min_cell_voltage_v
                && self.filtered_slope_c_per_s >= self.config.warn_slope_c_per_s);
        if stage == RunawayStage::EmergencyLand && !hard_emergency {
            stage = RunawayStage::EarlyWarning;
        }
        if stage == RunawayStage::EarlyWarning {
            self.warning_streak = self.warning_streak.saturating_add(1);
            if self.warning_streak >= self.config.sustained_warning_samples {
                stage = RunawayStage::EmergencyLand;
            }
        } else if stage < RunawayStage::EarlyWarning {
            self.warning_streak = 0;
        }
        if self.latched_emergency || stage == RunawayStage::EmergencyLand {
            self.latched_emergency = true;
            stage = RunawayStage::EmergencyLand;
        }
        let emergency_land = stage == RunawayStage::EmergencyLand;
        Ok(RunawayAssessment {
            stage,
            action: action_for_stage(stage),
            temp_c,
            slope_c_per_s: self.filtered_slope_c_per_s,
            imbalance,
            emergency_land,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_config_validation_rejects_invalid_bounds() {
        assert!(ThermalRunawayConfig::default().validate().is_ok());
        let mut cfg = ThermalRunawayConfig {
            warn_temp_c: 75.0,
            ..Default::default()
        };
        assert!(matches!(
            cfg.validate(),
            Err(ThermalRunawayError::InvalidConfig(_))
        ));
        cfg = ThermalRunawayConfig {
            slope_ema_alpha: 0.0,
            ..Default::default()
        };
        assert!(matches!(
            cfg.validate(),
            Err(ThermalRunawayError::InvalidConfig(_))
        ));
        cfg = ThermalRunawayConfig {
            sustained_warning_samples: 0,
            ..Default::default()
        };
        assert!(matches!(
            cfg.validate(),
            Err(ThermalRunawayError::InvalidConfig(_))
        ));
        cfg = ThermalRunawayConfig {
            warn_slope_c_per_s: f64::NAN,
            ..Default::default()
        };
        assert!(matches!(
            cfg.validate(),
            Err(ThermalRunawayError::InvalidConfig(_))
        ));
    }

    #[test]
    fn test_cell_imbalance_report_and_errors() {
        assert_eq!(
            compute_cell_imbalance(&[]),
            Err(ThermalRunawayError::EmptyCells)
        );
        assert_eq!(
            compute_cell_imbalance(&[3.8, f64::NAN]),
            Err(ThermalRunawayError::NonFiniteInput)
        );
        assert_eq!(
            compute_cell_imbalance(&[3.8, 0.0]),
            Err(ThermalRunawayError::InvalidCellVoltage)
        );
        let report = compute_cell_imbalance(&[4.12, 3.98, 4.10, 4.05]).unwrap();
        assert_eq!(report.weakest_cell, 1);
        assert!((report.min_v - 3.98).abs() < 1e-9);
        assert!((report.max_v - 4.12).abs() < 1e-9);
        assert!((report.spread_v - 0.14).abs() < 1e-9);
    }

    #[test]
    fn test_thermal_slope_computation_and_errors() {
        assert_eq!(
            compute_thermal_slope(30.0, 32.0, 0.0),
            Err(ThermalRunawayError::NonPositiveDt)
        );
        assert_eq!(
            compute_thermal_slope(f64::INFINITY, 32.0, 1.0),
            Err(ThermalRunawayError::NonFiniteInput)
        );
        let slope = compute_thermal_slope(35.0, 38.0, 2.0).unwrap();
        assert!((slope - 1.5).abs() < 1e-9);
    }

    #[test]
    fn test_stage_classification_and_action_mapping() {
        let cfg = ThermalRunawayConfig::default();
        let nom = compute_cell_imbalance(&[4.05, 4.04]).unwrap();
        let mild = compute_cell_imbalance(&[4.05, 3.95]).unwrap();
        let crit = compute_cell_imbalance(&[4.05, 3.80]).unwrap();
        let low = compute_cell_imbalance(&[3.15, 3.16]).unwrap();
        assert_eq!(
            classify_runaway_stage(35.0, 0.01, &nom, &cfg).unwrap(),
            RunawayStage::Nominal
        );
        assert_eq!(
            classify_runaway_stage(35.0, 0.01, &mild, &cfg).unwrap(),
            RunawayStage::Watch
        );
        assert_eq!(
            classify_runaway_stage(56.0, 0.01, &nom, &cfg).unwrap(),
            RunawayStage::EarlyWarning
        );
        assert_eq!(
            classify_runaway_stage(35.0, 0.20, &nom, &cfg).unwrap(),
            RunawayStage::EarlyWarning
        );
        assert_eq!(
            classify_runaway_stage(70.0, 0.01, &nom, &cfg).unwrap(),
            RunawayStage::EmergencyLand
        );
        assert_eq!(
            classify_runaway_stage(35.0, 0.50, &nom, &cfg).unwrap(),
            RunawayStage::EmergencyLand
        );
        assert_eq!(
            classify_runaway_stage(35.0, 0.01, &crit, &cfg).unwrap(),
            RunawayStage::EmergencyLand
        );
        assert_eq!(
            classify_runaway_stage(40.0, 0.16, &low, &cfg).unwrap(),
            RunawayStage::EmergencyLand
        );
        assert_eq!(
            action_for_stage(RunawayStage::EarlyWarning),
            GuardAction::ReturnToHome
        );
        assert_eq!(
            action_for_stage(RunawayStage::EmergencyLand),
            GuardAction::EmergencyLandNow
        );
    }

    #[test]
    fn test_guard_sustained_warning_escalates_and_latches() {
        let cfg = ThermalRunawayConfig {
            slope_ema_alpha: 1.0,
            sustained_warning_samples: 2,
            ..Default::default()
        };
        let mut guard = ThermalRunawayGuard::new(cfg).unwrap();
        let ok_cells = [4.05, 4.04, 4.06];
        let a0 = guard.update(0.0, 35.0, &ok_cells).unwrap();
        assert_eq!(a0.stage, RunawayStage::Nominal);
        let a1 = guard.update(1.0, 35.25, &ok_cells).unwrap();
        assert_eq!(a1.stage, RunawayStage::EarlyWarning);
        assert_eq!(a1.action, GuardAction::ReturnToHome);
        let a2 = guard.update(2.0, 35.50, &ok_cells).unwrap();
        assert_eq!(a2.stage, RunawayStage::EmergencyLand);
        assert!(a2.emergency_land && guard.is_emergency_latched());
        let cooled = guard.update(3.0, 30.0, &ok_cells).unwrap();
        assert_eq!(cooled.stage, RunawayStage::EmergencyLand);
        guard.reset();
        assert!(!guard.is_emergency_latched());
        assert_eq!(
            guard.update(4.0, 30.0, &ok_cells).unwrap().stage,
            RunawayStage::Nominal
        );
    }

    #[test]
    fn test_guard_rejects_non_monotonic_and_skips_tiny_dt() {
        let mut guard = ThermalRunawayGuard::new(ThermalRunawayConfig::default()).unwrap();
        let cells = [4.0, 4.0];
        guard.update(1.0, 30.0, &cells).unwrap();
        assert_eq!(
            guard.update(1.0, 30.0, &cells),
            Err(ThermalRunawayError::NonMonotonicTime)
        );
        assert_eq!(
            guard.update(0.5, 30.0, &cells),
            Err(ThermalRunawayError::NonMonotonicTime)
        );
        let tiny = guard.update(1.01, 45.0, &cells).unwrap();
        assert_eq!(tiny.slope_c_per_s, 0.0);
        assert_eq!(guard.filtered_slope_c_per_s(), 0.0);
    }

    #[test]
    fn test_guard_rejects_repeat_inside_min_interval() {
        let cfg = ThermalRunawayConfig::default();
        let mut guard = ThermalRunawayGuard::new(cfg).unwrap();
        let cells = [4.05, 4.04, 4.06];
        const ROOM_C: f64 = 25.0;
        let t0 = 1.0;
        let inside = t0 + cfg.min_dt_s * 0.5;
        let older = t0 + cfg.min_dt_s * 0.25;
        assert!(guard.update(t0, ROOM_C, &cells).is_ok());
        let accepted = guard.update(inside, ROOM_C, &cells).unwrap();
        assert_eq!(accepted.stage, RunawayStage::Nominal);
        let slope = guard.filtered_slope_c_per_s();
        let latched = guard.is_emergency_latched();
        assert_eq!(
            guard.update(inside, ROOM_C, &cells),
            Err(ThermalRunawayError::NonMonotonicTime)
        );
        assert_eq!(guard.filtered_slope_c_per_s(), slope);
        assert_eq!(guard.is_emergency_latched(), latched);
        assert_eq!(
            guard.update(older, ROOM_C, &cells),
            Err(ThermalRunawayError::NonMonotonicTime)
        );
        assert_eq!(guard.filtered_slope_c_per_s(), slope);
        assert_eq!(guard.is_emergency_latched(), latched);
        guard.reset();
        assert_eq!(
            guard.update(t0, ROOM_C, &cells).unwrap().stage,
            RunawayStage::Nominal
        );
    }

    #[test]
    fn test_single_lsb_step_at_20hz_does_not_latch_emergency() {
        let mut guard = ThermalRunawayGuard::new(ThermalRunawayConfig::default()).unwrap();
        let cells = [4.05, 4.04, 4.06, 4.05];
        assert_eq!(
            guard.update(0.00, 35.0, &cells).unwrap().stage,
            RunawayStage::Nominal
        );
        let step = guard.update(0.05, 35.1, &cells).unwrap();
        assert_ne!(step.stage, RunawayStage::EmergencyLand);
        assert!(!guard.is_emergency_latched());
        for i in 2..=40 {
            let t = i as f64 * 0.05;
            let res = guard.update(t, 35.1, &cells).unwrap();
            assert_ne!(res.stage, RunawayStage::EmergencyLand);
            assert!(!guard.is_emergency_latched());
        }
        assert_eq!(
            guard.update(2.05, 35.1, &cells).unwrap().stage,
            RunawayStage::Nominal
        );
    }

    #[test]
    fn test_classify_runaway_stage_rejects_non_finite_imbalance() {
        let cfg = ThermalRunawayConfig::default();
        let nan_imbalance = CellImbalanceReport {
            min_v: f64::NAN,
            max_v: 3.8,
            spread_v: f64::NAN,
            mean_v: 3.8,
            weakest_cell: 0,
        };
        assert_eq!(
            classify_runaway_stage(30.0, 0.0, &nan_imbalance, &cfg),
            Err(ThermalRunawayError::NonFiniteInput)
        );
    }
}
