//! Battery state and energy budget model for swarm agents.

/// Battery health and threshold status.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BatteryStatus {
    Nominal,
    Low,
    Critical,
    Depleted,
}

/// Configuration parameters for battery discharge modeling.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BatteryConfig {
    pub capacity_mah: f64,
    pub nominal_voltage: f64,
    pub hover_draw_amps: f64,
    pub low_pct: f64,
    pub critical_pct: f64,
}

impl Default for BatteryConfig {
    fn default() -> Self {
        Self {
            capacity_mah: 5000.0,
            nominal_voltage: 22.2,
            hover_draw_amps: 18.0,
            low_pct: 25.0,
            critical_pct: 12.0,
        }
    }
}

/// Instantaneous battery state of an agent.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BatteryState {
    pub remaining_mah: f64,
    pub voltage: f64,
    pub current_amps: f64,
}

/// Stateful battery discharge and energy budget tracker.
#[derive(Debug, Clone)]
pub struct BatteryModel {
    config: BatteryConfig,
    state: BatteryState,
}
