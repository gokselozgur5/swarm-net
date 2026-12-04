//! Deterministic chaos fault injector for swarm-net link simulation.

/// Configuration for probabilistic fault injection on simulated links.
#[derive(Debug, Clone, PartialEq)]
pub struct FaultConfig {
    pub enabled: bool,
    pub drop_rate: f64,
    pub corrupt_rate: f64,
    pub delay_rate: f64,
    pub delay_ms: u64,
    pub seed: u64,
}

impl Default for FaultConfig {
    fn default() -> Self {
        Self {
            enabled: false,
            drop_rate: 0.0,
            corrupt_rate: 0.0,
            delay_rate: 0.0,
            delay_ms: 0,
            seed: 0x5EED_C4A0,
        }
    }
}

/// Outcome of evaluating a single packet or link event.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FaultDecision {
    Pass,
    Drop,
    Corrupt,
    Delay(u64),
}

/// Cumulative counters for injected faults.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct FaultStats {
    pub total: u64,
    pub passed: u64,
    pub dropped: u64,
    pub corrupted: u64,
    pub delayed: u64,
}
