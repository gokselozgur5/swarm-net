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
            return Err(ThermalRunawayError::InvalidConfig("config fields must be finite"));
        }
        if self.warn_cell_imbalance_v <= 0.0
            || self.critical_cell_imbalance_v <= self.warn_cell_imbalance_v
        {
            return Err(ThermalRunawayError::InvalidConfig("invalid cell imbalance thresholds"));
        }
        if self.min_cell_voltage_v <= 0.0 || self.min_dt_s <= 0.0 {
            return Err(ThermalRunawayError::InvalidConfig("voltage and min_dt_s must be positive"));
        }
        if self.warn_slope_c_per_s <= 0.0
            || self.critical_slope_c_per_s <= self.warn_slope_c_per_s
            || self.critical_temp_c <= self.warn_temp_c
        {
            return Err(ThermalRunawayError::InvalidConfig("critical thresholds must exceed warn"));
        }
        if self.slope_ema_alpha <= 0.0 || self.slope_ema_alpha > 1.0 || self.sustained_warning_samples == 0 {
            return Err(ThermalRunawayError::InvalidConfig("invalid EMA alpha or sample count"));
        }
        Ok(())
    }
}
