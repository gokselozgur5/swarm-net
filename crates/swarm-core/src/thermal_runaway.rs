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
