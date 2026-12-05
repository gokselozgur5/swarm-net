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

/// Configuration for LiPo pre-heating, floor guard, and cold derating.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BatteryHeaterConfig {
    pub target_preheat_c: f64,
    pub thermal_floor_c: f64,
    pub hysteresis_c: f64,
    pub max_temp_cutoff_c: f64,
    pub min_flight_temp_c: f64,
    pub derate_start_temp_c: f64,
    pub derate_floor_temp_c: f64,
    pub min_derating_factor: f64,
    pub max_cell_temp_spread_c: f64,
    pub min_preflight_cell_v: f64,
    pub kp_duty: f64,
    pub ki_duty: f64,
    pub heater_power_w: f64,
}

impl Default for BatteryHeaterConfig {
    fn default() -> Self {
        Self {
            target_preheat_c: 20.0,
            thermal_floor_c: 10.0,
            hysteresis_c: 1.5,
            max_temp_cutoff_c: 45.0,
            min_flight_temp_c: 15.0,
            derate_start_temp_c: 15.0,
            derate_floor_temp_c: -10.0,
            min_derating_factor: 0.25,
            max_cell_temp_spread_c: 6.0,
            min_preflight_cell_v: 3.50,
            kp_duty: 0.15,
            ki_duty: 0.02,
            heater_power_w: 40.0,
        }
    }
}
