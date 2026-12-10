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

impl FlightMode {
    pub fn required_sensors(self) -> u8 {
        match self {
            Self::Manual => SensorHealth::RC_LINK,
            Self::Stabilize => SensorHealth::IMU | SensorHealth::RC_LINK,
            Self::AltHold => SensorHealth::IMU | SensorHealth::BARO | SensorHealth::RC_LINK,
            Self::Loiter => SensorHealth::ALL,
            Self::Auto | Self::Rtl => {
                SensorHealth::IMU | SensorHealth::BARO | SensorHealth::GPS | SensorHealth::COMPASS
            }
        }
    }

    pub fn fallback_mode(self) -> Option<Self> {
        match self {
            Self::Auto | Self::Loiter | Self::Rtl => Some(Self::AltHold),
            Self::AltHold => Some(Self::Stabilize),
            Self::Stabilize => Some(Self::Manual),
            Self::Manual => None,
        }
    }
}

impl FlightModeGuard {
    pub fn new(mode: FlightMode, health: SensorHealth, max_history: usize) -> Self {
        Self {
            mode,
            health,
            history: Vec::new(),
            max_history: max_history.max(1),
        }
    }

    pub fn request_mode(&mut self, target: FlightMode) -> Result<FlightMode, &'static str> {
        if target == self.mode {
            return Ok(self.mode);
        }
        if !self.health.has_all(target.required_sensors()) {
            return Err("required sensors unhealthy for target mode");
        }
        self.record(self.mode, target, false, "operator_request");
        self.mode = target;
        Ok(self.mode)
    }

    pub fn update_health(&mut self, health: SensorHealth) -> Option<FlightMode> {
        self.health = health;
        if self.health.has_all(self.mode.required_sensors()) {
            return None;
        }
        let mut candidate = self.mode.fallback_mode();
        while let Some(next_mode) = candidate {
            if self.health.has_all(next_mode.required_sensors()) {
                self.record(self.mode, next_mode, true, "sensor_failsafe");
                self.mode = next_mode;
                return Some(next_mode);
            }
            candidate = next_mode.fallback_mode();
        }
        None
    }

    fn record(
        &mut self,
        from: FlightMode,
        to: FlightMode,
        is_failsafe: bool,
        reason: &'static str,
    ) {
        if self.history.len() >= self.max_history {
            self.history.remove(0);
        }
        self.history.push(TransitionRecord {
            from,
            to,
            is_failsafe,
            reason,
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn allows_valid_transitions_when_sensors_healthy() {
        let mut guard =
            FlightModeGuard::new(FlightMode::Manual, SensorHealth(SensorHealth::ALL), 8);
        assert_eq!(
            guard.request_mode(FlightMode::Stabilize),
            Ok(FlightMode::Stabilize)
        );
        assert_eq!(guard.request_mode(FlightMode::Auto), Ok(FlightMode::Auto));
        assert_eq!(guard.history.len(), 2);
        assert!(!guard.history[0].is_failsafe);
    }

    #[test]
    fn blocks_transition_when_required_sensor_unhealthy() {
        let health = SensorHealth(SensorHealth::IMU | SensorHealth::RC_LINK);
        let mut guard = FlightModeGuard::new(FlightMode::Stabilize, health, 4);
        assert!(guard.request_mode(FlightMode::Loiter).is_err());
        assert_eq!(guard.mode, FlightMode::Stabilize);
        assert!(guard.history.is_empty());
    }

    #[test]
    fn downgrades_automatically_on_sensor_loss() {
        let mut guard =
            FlightModeGuard::new(FlightMode::Loiter, SensorHealth(SensorHealth::ALL), 2);
        let downgraded =
            guard.update_health(SensorHealth(SensorHealth::IMU | SensorHealth::RC_LINK));
        assert_eq!(downgraded, Some(FlightMode::Stabilize));
        assert_eq!(guard.mode, FlightMode::Stabilize);
        assert!(guard.history[0].is_failsafe);
    }

    #[test]
    fn bounds_transition_history_to_max_history() {
        let mut guard =
            FlightModeGuard::new(FlightMode::Manual, SensorHealth(SensorHealth::ALL), 2);
        let _ = guard.request_mode(FlightMode::Stabilize);
        let _ = guard.request_mode(FlightMode::AltHold);
        let _ = guard.request_mode(FlightMode::Auto);
        assert_eq!(guard.history.len(), 2);
        assert_eq!(guard.history[0].to, FlightMode::AltHold);
        assert_eq!(guard.history[1].to, FlightMode::Auto);
    }
}
