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

impl BatteryModel {
    pub fn new(config: BatteryConfig) -> Self {
        let state = BatteryState {
            remaining_mah: config.capacity_mah.max(0.0),
            voltage: config.nominal_voltage,
            current_amps: config.hover_draw_amps,
        };
        Self { config, state }
    }

    pub fn state(&self) -> BatteryState {
        self.state
    }

    pub fn percentage(&self) -> f64 {
        if self.config.capacity_mah <= 0.0 {
            return 0.0;
        }
        ((self.state.remaining_mah / self.config.capacity_mah) * 100.0).clamp(0.0, 100.0)
    }

    pub fn status(&self) -> BatteryStatus {
        let pct = self.percentage();
        if pct <= 0.0 {
            BatteryStatus::Depleted
        } else if pct <= self.config.critical_pct {
            BatteryStatus::Critical
        } else if pct <= self.config.low_pct {
            BatteryStatus::Low
        } else {
            BatteryStatus::Nominal
        }
    }

    pub fn step(&mut self, dt_secs: f64, load_amps: f64) -> BatteryStatus {
        let amps = load_amps.max(0.0);
        let consumed_mah = amps * (dt_secs.max(0.0) / 3600.0) * 1000.0;
        self.state.remaining_mah = (self.state.remaining_mah - consumed_mah).max(0.0);
        self.state.current_amps = amps;
        self.status()
    }

    pub fn remaining_flight_secs(&self) -> f64 {
        let amps = self.state.current_amps.max(self.config.hover_draw_amps);
        if amps <= 0.0 || self.state.remaining_mah <= 0.0 {
            return 0.0;
        }
        (self.state.remaining_mah / 1000.0) / amps * 3600.0
    }

    pub fn needs_rtl(&self) -> bool {
        matches!(self.status(), BatteryStatus::Critical | BatteryStatus::Depleted)
    }
}
