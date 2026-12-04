//! Proportional-Integral-Derivative (PID) controller with anti-windup clamping.

/// Configuration parameters for a [`PidController`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PidConfig {
    pub kp: f64,
    pub ki: f64,
    pub kd: f64,
    pub output_min: f64,
    pub output_max: f64,
    pub integral_limit: f64,
}

impl PidConfig {
    /// Creates a new PID configuration with symmetric output and integral limits.
    pub fn new(kp: f64, ki: f64, kd: f64, max_output: f64) -> Self {
        let limit = max_output.abs();
        Self {
            kp,
            ki,
            kd,
            output_min: -limit,
            output_max: limit,
            integral_limit: limit,
        }
    }
}

/// Stateful discrete-time PID controller.
#[derive(Debug, Clone)]
pub struct PidController {
    config: PidConfig,
    integral: f64,
    prev_error: f64,
    has_prev: bool,
}

impl PidController {
    /// Creates a new controller from the given configuration.
    pub fn new(config: PidConfig) -> Self {
        Self {
            config,
            integral: 0.0,
            prev_error: 0.0,
            has_prev: false,
        }
    }

    /// Resets accumulated integral and derivative state.
    pub fn reset(&mut self) {
        self.integral = 0.0;
        self.prev_error = 0.0;
        self.has_prev = false;
    }
}
