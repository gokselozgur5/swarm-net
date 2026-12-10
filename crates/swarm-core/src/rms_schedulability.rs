/// Periodic real-time task specification for Rate-Monotonic Scheduling.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RmsTask {
    pub period: f64,
    pub wcet: f64,
}

/// Output of the Rate-Monotonic Scheduling exact RTA and Liu-Layland check.
#[derive(Debug, Clone, PartialEq)]
pub struct RmsResult {
    pub utilization: f64,
    pub liu_layland_bound: f64,
    pub liu_layland_pass: bool,
    pub rta_schedulable: bool,
    pub response_times: Vec<f64>,
}

/// Validation errors for RMS task sets.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RmsError {
    EmptyTasks,
    InvalidPeriod,
    InvalidWcet,
}

/// Validates that all tasks have finite, strictly positive periods and WCETs.
pub fn validate_tasks(tasks: &[RmsTask]) -> Result<(), RmsError> {
    if tasks.is_empty() {
        return Err(RmsError::EmptyTasks);
    }
    for task in tasks {
        if !task.period.is_finite() || task.period <= 0.0 {
            return Err(RmsError::InvalidPeriod);
        }
        if !task.wcet.is_finite() || task.wcet <= 0.0 {
            return Err(RmsError::InvalidWcet);
        }
    }
    Ok(())
}
