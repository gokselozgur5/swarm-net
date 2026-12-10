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

/// Compute total CPU utilization U = sum(wcet_i / period_i).
pub fn cpu_utilization(tasks: &[EdfTask]) -> Result<f64, EdfError> {
    let mut total = 0.0_f64;
    for task in tasks {
        if !task.wcet.is_finite() || task.wcet <= 0.0 {
            return Err(EdfError::InvalidWcet);
        }
        if !task.period.is_finite() || task.period <= 0.0 {
            return Err(EdfError::InvalidPeriod);
        }
        total += task.wcet / task.period;
    }
    Ok(total)
}

/// Return true when the periodic task set satisfies the EDF bound (U <= 1.0).
pub fn is_edf_schedulable(tasks: &[EdfTask]) -> Result<bool, EdfError> {
    Ok(cpu_utilization(tasks)? <= 1.0)
}

/// Return true if any ready task has already missed its absolute deadline at `now`.
pub fn has_deadline_miss(tasks: &[EdfTask], now: f64) -> Result<bool, EdfError> {
    if !now.is_finite() || now < 0.0 {
        return Err(EdfError::InvalidDeadline);
    }
    Ok(tasks.iter().any(|t| now > t.abs_deadline))
}

/// Select the task with the earliest absolute deadline (tie-break by lowest id).
pub fn select_next_task(tasks: &[EdfTask]) -> Option<EdfTask> {
    tasks
        .iter()
        .copied()
        .min_by(|a, b| a.abs_deadline.total_cmp(&b.abs_deadline).then(a.id.cmp(&b.id)))
}
