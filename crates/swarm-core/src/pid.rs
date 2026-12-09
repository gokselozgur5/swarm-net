//! Proportional-Integral-Derivative (PID) controller with anti-windup clamping.

use std::fmt;

/// Validation error returned when constructing a PID controller with invalid limits.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PidError {
    InvalidOutputLimits,
    InvalidIntegralLimit,
}

impl fmt::Display for PidError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidOutputLimits => write!(f, "output limits must be finite with min <= max"),
            Self::InvalidIntegralLimit => {
                write!(f, "integral limit must be non-negative and not NaN")
            }
        }
    }
}

impl std::error::Error for PidError {}

/// Configuration parameters for a [`PidController`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PidConfig {
    pub kp: f64,
    pub ki: f64,
    pub kd: f64,
    pub output_min: f64,
    pub output_max: f64,
    /// Maximum magnitude of the accumulated error integral (in error-seconds).
    pub integral_limit: f64,
}

impl PidConfig {
    /// Creates a new PID configuration with symmetric output limits and an
    /// integral limit scaled to `max_output / |ki|` (unbounded when `ki == 0`).
    pub fn new(kp: f64, ki: f64, kd: f64, max_output: f64) -> Self {
        let limit = max_output.abs();
        let integral_limit = if ki.abs() > 0.0 {
            limit / ki.abs()
        } else {
            f64::INFINITY
        };
        Self {
            kp,
            ki,
            kd,
            output_min: -limit,
            output_max: limit,
            integral_limit,
        }
    }

    /// Validates output and integral limits before controller construction.
    pub fn validate(&self) -> Result<(), PidError> {
        if !self.output_min.is_finite()
            || !self.output_max.is_finite()
            || self.output_min > self.output_max
        {
            return Err(PidError::InvalidOutputLimits);
        }
        if self.integral_limit.is_nan() || self.integral_limit < 0.0 {
            return Err(PidError::InvalidIntegralLimit);
        }
        Ok(())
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

    /// Creates a new controller after validating configuration limits.
    pub fn try_new(config: PidConfig) -> Result<Self, PidError> {
        config.validate()?;
        Ok(Self::new(config))
    }

    /// Resets accumulated integral and derivative state.
    pub fn reset(&mut self) {
        self.integral = 0.0;
        self.prev_error = 0.0;
        self.has_prev = false;
    }

    /// Computes the next control output for `setpoint` and `measurement` over `dt` seconds.
    pub fn update(&mut self, setpoint: f64, measurement: f64, dt: f64) -> f64 {
        if !dt.is_finite() || dt <= 0.0 || !setpoint.is_finite() || !measurement.is_finite() {
            return 0.0;
        }
        let error = setpoint - measurement;
        let p = self.config.kp * error;

        let limit = self.config.integral_limit.abs();
        let next_integral = self.integral + error * dt;
        self.integral = if limit.is_finite() {
            next_integral.clamp(-limit, limit)
        } else if limit.is_nan() {
            0.0
        } else {
            next_integral
        };
        let i = self.config.ki * self.integral;

        let d = if self.has_prev {
            self.config.kd * ((error - self.prev_error) / dt)
        } else {
            0.0
        };
        self.prev_error = error;
        self.has_prev = true;

        let raw = p + i + d;
        if self.config.output_min.is_finite()
            && self.config.output_max.is_finite()
            && self.config.output_min <= self.config.output_max
        {
            raw.clamp(self.config.output_min, self.config.output_max)
        } else {
            0.0
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn proportional_and_clamping() {
        let mut pid = PidController::new(PidConfig::new(2.0, 0.0, 0.0, 5.0));
        assert!((pid.update(10.0, 8.0, 0.1) - 4.0).abs() < 1e-9);
        assert!((pid.update(10.0, 0.0, 0.1) - 5.0).abs() < 1e-9);
    }

    #[test]
    fn integral_anti_windup_and_reset() {
        let mut pid = PidController::new(PidConfig::new(0.0, 1.0, 0.0, 2.0));
        assert!((pid.update(10.0, 0.0, 1.0) - 2.0).abs() < 1e-9);
        pid.reset();
        assert!((pid.update(1.0, 0.0, 0.5) - 0.5).abs() < 1e-9);
    }

    #[test]
    fn derivative_and_non_positive_dt() {
        let mut pid = PidController::new(PidConfig::new(0.0, 0.0, 1.0, 100.0));
        assert_eq!(pid.update(10.0, 0.0, 0.0), 0.0);
        assert_eq!(pid.update(10.0, 5.0, 1.0), 0.0);
        assert!((pid.update(10.0, 7.0, 1.0) + 2.0).abs() < 1e-9);
    }
}
