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
