//! Earliest-Deadline-First (EDF) real-time periodic task scheduler.

/// Error returned when a task parameter or schedule input is invalid.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum EdfError {
    /// Period must be finite and strictly positive.
    InvalidPeriod,
    /// Worst-case execution time must be finite and strictly positive.
    InvalidWcet,
    /// Absolute deadline must be finite and non-negative.
    InvalidDeadline,
}

/// Periodic real-time task descriptor for EDF analysis and dispatch.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EdfTask {
    /// Unique task identifier.
    pub id: u32,
    /// Worst-case execution time in seconds.
    pub wcet: f64,
    /// Task period in seconds.
    pub period: f64,
    /// Absolute deadline in seconds.
    pub abs_deadline: f64,
}

impl EdfTask {
    /// Construct and validate a periodic EDF task.
    pub fn new(id: u32, wcet: f64, period: f64, abs_deadline: f64) -> Result<Self, EdfError> {
        if !wcet.is_finite() || wcet <= 0.0 {
            return Err(EdfError::InvalidWcet);
        }
        if !period.is_finite() || period <= 0.0 {
            return Err(EdfError::InvalidPeriod);
        }
        if !abs_deadline.is_finite() || abs_deadline < 0.0 {
            return Err(EdfError::InvalidDeadline);
        }
        Ok(Self {
            id,
            wcet,
            period,
            abs_deadline,
        })
    }
}
