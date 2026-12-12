/// Telemetry-link circuit breaker state.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CircuitState {
    Closed,
    Open,
    HalfOpen,
}

/// Errors returned when constructing a circuit breaker FSM.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CircuitBreakerError {
    InvalidThreshold,
    InvalidCooldown,
    NonFiniteTime,
}

/// Configuration for the telemetry-link circuit breaker FSM.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CircuitBreakerConfig {
    pub failure_threshold: u32,
    pub cooldown_secs: f64,
}

/// Closed/Open/HalfOpen circuit breaker FSM.
#[derive(Debug, Clone, PartialEq)]
pub struct CircuitBreakerFsm {
    config: CircuitBreakerConfig,
    state: CircuitState,
    consecutive_failures: u32,
    opened_at_secs: Option<f64>,
    probe_in_flight: bool,
}

impl CircuitBreakerFsm {
    /// Creates a new circuit breaker FSM after validating config.
    pub fn new(config: CircuitBreakerConfig) -> Result<Self, CircuitBreakerError> {
        if config.failure_threshold == 0 {
            return Err(CircuitBreakerError::InvalidThreshold);
        }
        if !config.cooldown_secs.is_finite() || config.cooldown_secs <= 0.0 {
            return Err(CircuitBreakerError::InvalidCooldown);
        }
        Ok(Self {
            config,
            state: CircuitState::Closed,
            consecutive_failures: 0,
            opened_at_secs: None,
            probe_in_flight: false,
        })
    }

    /// Returns the current circuit state.
    pub fn state(&self) -> CircuitState {
        self.state
    }

    /// Returns the current consecutive failure count.
    pub fn consecutive_failures(&self) -> u32 {
        self.consecutive_failures
    }

    /// Returns true if a request is permitted at `now_secs`.
    pub fn allow_request(&mut self, now_secs: f64) -> bool {
        match self.state {
            CircuitState::Closed => true,
            CircuitState::Open => {
                if let Some(opened) = self.opened_at_secs {
                    if now_secs.is_finite() && (now_secs - opened) >= self.config.cooldown_secs {
                        self.state = CircuitState::HalfOpen;
                        self.probe_in_flight = true;
                        return true;
                    }
                }
                false
            }
            CircuitState::HalfOpen => {
                if self.probe_in_flight {
                    return false;
                }
                self.probe_in_flight = true;
                true
            }
        }
    }

    /// Records a successful request, closing the circuit from HalfOpen.
    pub fn record_success(&mut self) {
        self.consecutive_failures = 0;
        if self.state == CircuitState::HalfOpen {
            self.state = CircuitState::Closed;
            self.opened_at_secs = None;
            self.probe_in_flight = false;
        }
    }

    /// Records a failed request, opening the circuit when threshold is reached.
    pub fn record_failure(&mut self, now_secs: f64) -> Result<(), CircuitBreakerError> {
        if !now_secs.is_finite() {
            return Err(CircuitBreakerError::NonFiniteTime);
        }
        self.consecutive_failures = self.consecutive_failures.saturating_add(1);
        let should_open = match self.state {
            CircuitState::Closed => self.consecutive_failures >= self.config.failure_threshold,
            CircuitState::HalfOpen | CircuitState::Open => true,
        };
        if should_open {
            self.state = CircuitState::Open;
            self.opened_at_secs = Some(now_secs);
            self.probe_in_flight = false;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_config_validation() {
        assert_eq!(
            CircuitBreakerFsm::new(CircuitBreakerConfig {
                failure_threshold: 0,
                cooldown_secs: 5.0,
            }),
            Err(CircuitBreakerError::InvalidThreshold)
        );
        for bad in [0.0, -1.0, f64::NAN, f64::INFINITY] {
            assert_eq!(
                CircuitBreakerFsm::new(CircuitBreakerConfig {
                    failure_threshold: 2,
                    cooldown_secs: bad,
                }),
                Err(CircuitBreakerError::InvalidCooldown)
            );
        }
    }

    #[test]
    fn test_closed_open_half_open_recovery_and_reopen() {
        let mut fsm = CircuitBreakerFsm::new(CircuitBreakerConfig {
            failure_threshold: 2,
            cooldown_secs: 10.0,
        })
        .unwrap();
        assert!(fsm.allow_request(0.0));
        fsm.record_failure(1.0).unwrap();
        assert_eq!(fsm.state(), CircuitState::Closed);
        fsm.record_success();
        assert_eq!(fsm.consecutive_failures(), 0);

        fsm.record_failure(2.0).unwrap();
        fsm.record_failure(3.0).unwrap();
        assert_eq!(fsm.state(), CircuitState::Open);
        assert!(!fsm.allow_request(12.9));
        assert!(fsm.allow_request(13.0));
        assert_eq!(fsm.state(), CircuitState::HalfOpen);
        assert!(!fsm.allow_request(13.5));

        fsm.record_failure(14.0).unwrap();
        assert_eq!(fsm.state(), CircuitState::Open);
        assert!(fsm.allow_request(24.0));
        fsm.record_success();
        assert_eq!(fsm.state(), CircuitState::Closed);
    }

    #[test]
    fn test_non_finite_failure_time_stays_closed() {
        let mut fsm = CircuitBreakerFsm::new(CircuitBreakerConfig {
            failure_threshold: 1,
            cooldown_secs: 1.0,
        })
        .unwrap();
        assert_eq!(
            fsm.record_failure(f64::NAN),
            Err(CircuitBreakerError::NonFiniteTime)
        );
        assert_eq!(fsm.state(), CircuitState::Closed);
        assert_eq!(fsm.consecutive_failures(), 0);

        fsm.record_failure(0.0).unwrap();
        assert_eq!(fsm.state(), CircuitState::Open);
        assert!(!fsm.allow_request(0.9));
        assert!(fsm.allow_request(1.0));
        assert_eq!(fsm.state(), CircuitState::HalfOpen);
    }
}
