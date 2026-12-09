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

    /// Returns the current barrier phase index.
    pub fn phase(&self) -> u64 {
        self.phase
    }

    /// Returns the number of distinct nodes arrived in the current phase.
    pub fn arrived_count(&self) -> usize {
        self.arrived.len()
    }

    /// Records a node arrival and evaluates whether the barrier releases.
    pub fn arrive(&mut self, node_id: u32, now_sec: f64) -> BarrierState {
        self.arrived.insert(node_id);
        let state = self.poll(now_sec);
        if state != BarrierState::Waiting {
            self.advance_phase(now_sec);
        }
        state
    }

    /// Checks whether quorum or timeout has been reached without adding an arrival.
    pub fn poll(&self, now_sec: f64) -> BarrierState {
        if self.arrived.len() >= self.config.quorum_size {
            return BarrierState::ReleasedByQuorum;
        }
        if now_sec - self.phase_start_sec >= self.config.timeout_sec {
            return BarrierState::ReleasedByTimeout;
        }
        BarrierState::Waiting
    }

    /// Advances to the next phase and clears arrived nodes.
    pub fn advance_phase(&mut self, now_sec: f64) {
        self.phase += 1;
        self.arrived.clear();
        self.phase_start_sec = now_sec;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_zero_quorum_and_invalid_timeout() {
        assert_eq!(
            TokenRingBarrier::new(
                BarrierConfig {
                    quorum_size: 0,
                    timeout_sec: 1.0
                },
                0.0
            )
            .unwrap_err(),
            BarrierError::ZeroQuorum
        );
        assert_eq!(
            TokenRingBarrier::new(
                BarrierConfig {
                    quorum_size: 2,
                    timeout_sec: -0.5
                },
                0.0
            )
            .unwrap_err(),
            BarrierError::InvalidTimeout
        );
    }

    #[test]
    fn releases_on_quorum_and_advances_phase() {
        let cfg = BarrierConfig {
            quorum_size: 2,
            timeout_sec: 5.0,
        };
        let mut barrier = TokenRingBarrier::new(cfg, 0.0).unwrap();
        assert_eq!(barrier.arrive(1, 1.0), BarrierState::Waiting);
        assert_eq!(barrier.arrive(1, 1.5), BarrierState::Waiting);
        assert_eq!(barrier.arrived_count(), 1);
        assert_eq!(barrier.arrive(2, 2.0), BarrierState::ReleasedByQuorum);
        assert_eq!(barrier.phase(), 1);
        assert_eq!(barrier.arrived_count(), 0);
    }

    #[test]
    fn releases_on_timeout() {
        let cfg = BarrierConfig {
            quorum_size: 3,
            timeout_sec: 2.0,
        };
        let mut barrier = TokenRingBarrier::new(cfg, 10.0).unwrap();
        assert_eq!(barrier.arrive(1, 11.0), BarrierState::Waiting);
        assert_eq!(barrier.poll(12.0), BarrierState::ReleasedByTimeout);
        assert_eq!(barrier.arrive(2, 12.0), BarrierState::ReleasedByTimeout);
        assert_eq!(barrier.phase(), 1);
    }
}
