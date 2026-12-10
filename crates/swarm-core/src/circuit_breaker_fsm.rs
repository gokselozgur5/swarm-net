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
}
