//! Sensor-gated UAV flight-mode transition guard and failsafe downgrade.

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FlightMode {
    Manual,
    Stabilize,
    AltHold,
    Loiter,
    Auto,
    Rtl,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SensorHealth(pub u8);

impl SensorHealth {
    pub const NONE: u8 = 0;
    pub const IMU: u8 = 1 << 0;
    pub const BARO: u8 = 1 << 1;
    pub const GPS: u8 = 1 << 2;
    pub const COMPASS: u8 = 1 << 3;
    pub const RC_LINK: u8 = 1 << 4;
    pub const ALL: u8 = Self::IMU | Self::BARO | Self::GPS | Self::COMPASS | Self::RC_LINK;

    pub fn has_all(self, required: u8) -> bool {
        (self.0 & required) == required
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct TransitionRecord {
    pub from: FlightMode,
    pub to: FlightMode,
    pub is_failsafe: bool,
    pub reason: &'static str,
}

#[derive(Debug, Clone)]
pub struct FlightModeGuard {
    pub mode: FlightMode,
    pub health: SensorHealth,
    pub history: Vec<TransitionRecord>,
    pub max_history: usize,
}
