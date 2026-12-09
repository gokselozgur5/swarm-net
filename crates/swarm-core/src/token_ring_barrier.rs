use std::collections::BTreeSet;

/// Configuration for the distributed token-ring phase barrier.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BarrierConfig {
    pub quorum_size: usize,
    pub timeout_sec: f64,
}

/// Errors returned by barrier construction or arrival operations.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BarrierError {
    ZeroQuorum,
    InvalidTimeout,
}

/// Current phase and release status of the barrier.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BarrierState {
    Waiting,
    ReleasedByQuorum,
    ReleasedByTimeout,
}

/// Deterministic phase-synchronization barrier with quorum and timeout release.
#[derive(Debug, Clone)]
pub struct TokenRingBarrier {
    pub(crate) config: BarrierConfig,
    pub(crate) phase: u64,
    pub(crate) arrived: BTreeSet<u32>,
    pub(crate) phase_start_sec: f64,
}

impl TokenRingBarrier {
    /// Creates a new barrier after validating quorum size and timeout.
    pub fn new(config: BarrierConfig, start_time_sec: f64) -> Result<Self, BarrierError> {
        if config.quorum_size == 0 {
            return Err(BarrierError::ZeroQuorum);
        }
        if !config.timeout_sec.is_finite() || config.timeout_sec <= 0.0 {
            return Err(BarrierError::InvalidTimeout);
        }
        Ok(Self {
            config,
            phase: 0,
            arrived: BTreeSet::new(),
            phase_start_sec: start_time_sec,
        })
    }
}
