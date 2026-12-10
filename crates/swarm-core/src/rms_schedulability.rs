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

/// Computes Liu-Layland bound and exact fixed-point RTA schedulability.
pub fn analyze_rms(tasks: &[RmsTask]) -> Result<RmsResult, RmsError> {
    validate_tasks(tasks)?;
    let mut sorted = tasks.to_vec();
    sorted.sort_by(|a, b| a.period.total_cmp(&b.period));
    let n = sorted.len() as f64;
    let utilization: f64 = sorted.iter().map(|t| t.wcet / t.period).sum();
    let liu_layland_bound = n * (2.0_f64.powf(1.0 / n) - 1.0);
    let mut response_times = Vec::with_capacity(sorted.len());
    let mut rta_schedulable = true;
    for (i, task) in sorted.iter().enumerate() {
        let mut r = task.wcet;
        loop {
            let interference: f64 = sorted[..i]
                .iter()
                .map(|hp| (r / hp.period).ceil() * hp.wcet)
                .sum();
            let next_r = task.wcet + interference;
            if next_r > task.period {
                rta_schedulable = false;
                r = next_r;
                break;
            }
            if (next_r - r).abs() <= 1e-12 {
                r = next_r;
                break;
            }
            r = next_r;
        }
        response_times.push(r);
    }
    Ok(RmsResult {
        utilization,
        liu_layland_bound,
        liu_layland_pass: utilization <= liu_layland_bound,
        rta_schedulable,
        response_times,
    })
}
