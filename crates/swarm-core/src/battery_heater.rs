//! Cold-weather LiPo battery pre-heat and thermal floor guard.

/// Errors returned by battery heater configuration and telemetry validation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BatteryHeaterError {
    InvalidConfig(&'static str),
    NonFiniteInput,
    EmptyCells,
    NonPositiveDt,
}

/// Active operating mode of the cold-weather battery heater controller.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HeaterMode {
    Off,
    Preheat,
    MaintainFloor,
    ThermalHold,
    FaultCutoff,
}

/// Pre-flight thermal and voltage readiness gate status.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PreflightStatus {
    Ready,
    HeatingRequired,
    BlockedCellSpread,
    BlockedLowVoltage,
    BlockedOverTemp,
}
