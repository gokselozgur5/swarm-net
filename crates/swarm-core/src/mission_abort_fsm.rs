//! Deterministic safety-critical mission abort finite state machine.

/// Operational states for the mission abort FSM.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MissionState {
    Active,
    Holding,
    ReturningToLaunch,
    EmergencyLanding,
    Aborted,
}

/// Triggers that can escalate or abort the active mission.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AbortTrigger {
    None,
    CommsLoss,
    LowBattery,
    OperatorAbort,
    GeofenceBreach,
    CriticalBattery,
    HardwareFault,
}

/// Configuration parameters for mission abort transitions.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AbortConfig {
    pub hold_timeout_s: f64,
    pub allow_resume_from_hold: bool,
}

impl Default for AbortConfig {
    fn default() -> Self {
        Self {
            hold_timeout_s: 15.0,
            allow_resume_from_hold: true,
        }
    }
}

/// Deterministic FSM managing mission abort, RTL, and emergency landing.
#[derive(Debug, Clone)]
pub struct MissionAbortFsm {
    config: AbortConfig,
    state: MissionState,
    active_trigger: AbortTrigger,
    hold_elapsed_s: f64,
}

impl MissionAbortFsm {
    /// Create a new FSM in the `Active` state.
    pub fn new(config: AbortConfig) -> Self {
        Self {
            config,
            state: MissionState::Active,
            active_trigger: AbortTrigger::None,
            hold_elapsed_s: 0.0,
        }
    }

    pub fn state(&self) -> MissionState {
        self.state
    }

    pub fn active_trigger(&self) -> AbortTrigger {
        self.active_trigger
    }

    pub fn trigger_priority(trigger: AbortTrigger) -> u8 {
        match trigger {
            AbortTrigger::None => 0,
            AbortTrigger::CommsLoss => 1,
            AbortTrigger::LowBattery => 2,
            AbortTrigger::OperatorAbort | AbortTrigger::GeofenceBreach => 3,
            AbortTrigger::CriticalBattery | AbortTrigger::HardwareFault => 4,
        }
    }

    /// Evaluate a trigger and elapsed time step, returning the resulting state.
    pub fn evaluate(&mut self, trigger: AbortTrigger, dt_s: f64) -> MissionState {
        if Self::trigger_priority(trigger) > Self::trigger_priority(self.active_trigger) {
            self.active_trigger = trigger;
            self.state = match trigger {
                AbortTrigger::None => MissionState::Active,
                AbortTrigger::CommsLoss => {
                    self.hold_elapsed_s = 0.0;
                    MissionState::Holding
                }
                AbortTrigger::LowBattery | AbortTrigger::GeofenceBreach => {
                    MissionState::ReturningToLaunch
                }
                AbortTrigger::OperatorAbort => MissionState::Aborted,
                AbortTrigger::CriticalBattery | AbortTrigger::HardwareFault => {
                    MissionState::EmergencyLanding
                }
            };
        } else if self.state == MissionState::Holding && dt_s.is_finite() && dt_s > 0.0 {
            self.hold_elapsed_s += dt_s;
            if self.hold_elapsed_s >= self.config.hold_timeout_s {
                self.state = MissionState::ReturningToLaunch;
            }
        }
        self.state
    }

    /// Resume mission if currently holding and resume is permitted.
    pub fn resume(&mut self) -> Result<MissionState, &'static str> {
        if self.state != MissionState::Holding || !self.config.allow_resume_from_hold {
            return Err("cannot resume from current state");
        }
        self.state = MissionState::Active;
        self.active_trigger = AbortTrigger::None;
        self.hold_elapsed_s = 0.0;
        Ok(self.state)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn priority_override_prevents_downgrade() {
        let mut fsm = MissionAbortFsm::new(AbortConfig::default());
        assert_eq!(
            fsm.evaluate(AbortTrigger::CommsLoss, 0.0),
            MissionState::Holding
        );
        assert_eq!(
            fsm.evaluate(AbortTrigger::CriticalBattery, 0.0),
            MissionState::EmergencyLanding
        );
        assert_eq!(
            fsm.evaluate(AbortTrigger::CommsLoss, 1.0),
            MissionState::EmergencyLanding
        );
        assert_eq!(fsm.active_trigger(), AbortTrigger::CriticalBattery);
    }

    #[test]
    fn hold_timeout_escalates_to_rtl() {
        let cfg = AbortConfig {
            hold_timeout_s: 5.0,
            allow_resume_from_hold: true,
        };
        let mut fsm = MissionAbortFsm::new(cfg);
        assert_eq!(
            fsm.evaluate(AbortTrigger::CommsLoss, 0.0),
            MissionState::Holding
        );
        assert_eq!(fsm.evaluate(AbortTrigger::None, 3.0), MissionState::Holding);
        assert_eq!(
            fsm.evaluate(AbortTrigger::None, 2.0),
            MissionState::ReturningToLaunch
        );
    }

    #[test]
    fn resume_only_allowed_from_holding() {
        let mut fsm = MissionAbortFsm::new(AbortConfig::default());
        assert!(fsm.resume().is_err());
        fsm.evaluate(AbortTrigger::CommsLoss, 0.0);
        assert_eq!(fsm.resume().unwrap(), MissionState::Active);
        assert_eq!(fsm.active_trigger(), AbortTrigger::None);
        fsm.evaluate(AbortTrigger::OperatorAbort, 0.0);
        assert!(fsm.resume().is_err());
    }
}
