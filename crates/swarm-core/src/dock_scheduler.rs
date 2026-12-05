//! Multi-UAV charging dock queue ordering, pad reservation, and turnaround scheduling.

use std::cmp::Ordering;

/// Errors returned by multi-UAV dock scheduling operations.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DockSchedulerError {
    InvalidConfig,
    InvalidRequest,
    InvalidTime,
    PadNotFound,
    PadIdle,
    DuplicateDrone,
}

/// Dispatch urgency tier for a UAV requesting dock access.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum DockPriority {
    Normal = 0,
    High = 1,
    Emergency = 2,
}

/// Configuration for multi-pad charging dock capacity and turnaround rates.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DockSchedulerConfig {
    pub pad_count: usize,
    pub charge_rate_pct_per_sec: f64,
    pub target_soc_pct: f64,
    pub landing_overhead_sec: f64,
    pub takeoff_overhead_sec: f64,
}

impl Default for DockSchedulerConfig {
    fn default() -> Self {
        Self {
            pad_count: 2,
            charge_rate_pct_per_sec: 1.5,
            target_soc_pct: 95.0,
            landing_overhead_sec: 12.0,
            takeoff_overhead_sec: 8.0,
        }
    }
}

impl DockSchedulerConfig {
    /// Validates pad count, charging rate, target SoC, and overhead durations.
    pub fn validate(&self) -> Result<(), DockSchedulerError> {
        let non_neg = [self.landing_overhead_sec, self.takeoff_overhead_sec]
            .iter()
            .all(|v| v.is_finite() && *v >= 0.0);
        if self.pad_count == 0
            || !self.charge_rate_pct_per_sec.is_finite()
            || self.charge_rate_pct_per_sec <= 0.0
            || !(0.0..=100.0).contains(&self.target_soc_pct)
            || !non_neg
        {
            return Err(DockSchedulerError::InvalidConfig);
        }
        Ok(())
    }
}

/// Incoming UAV request for charging dock access.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DockRequest {
    pub drone_id: u32,
    pub soc_pct: f64,
    pub battery_margin_pct: f64,
    pub priority: DockPriority,
    pub arrival_sec: f64,
}

impl DockRequest {
    /// Validates finite battery metrics and non-negative arrival timestamp.
    pub fn validate(&self) -> Result<(), DockSchedulerError> {
        if !(0.0..=100.0).contains(&self.soc_pct)
            || !self.battery_margin_pct.is_finite()
            || !self.arrival_sec.is_finite()
            || self.arrival_sec < 0.0
        {
            return Err(DockSchedulerError::InvalidRequest);
        }
        Ok(())
    }
}

/// Active pad slot reservation assigned to a UAV.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PadReservation {
    pub pad_id: usize,
    pub drone_id: u32,
    pub reserved_until_sec: f64,
    pub estimated_turnaround_sec: f64,
}

/// Current state of a single charging pad in the dock array.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PadSlotState {
    pub pad_id: usize,
    pub occupant: Option<PadReservation>,
}

/// Estimates total dock turnaround duration (landing + charging + takeoff) in seconds.
pub fn estimate_turnaround_sec(
    soc_pct: f64,
    cfg: &DockSchedulerConfig,
) -> Result<f64, DockSchedulerError> {
    cfg.validate()?;
    if !(0.0..=100.0).contains(&soc_pct) {
        return Err(DockSchedulerError::InvalidRequest);
    }
    let delta_soc = (cfg.target_soc_pct - soc_pct).max(0.0);
    let charge_sec = delta_soc / cfg.charge_rate_pct_per_sec;
    Ok(cfg.landing_overhead_sec + charge_sec + cfg.takeoff_overhead_sec)
}

/// Orders dock requests by priority descending, then battery margin, SoC, arrival, and drone ID ascending.
pub fn compare_dock_requests(a: &DockRequest, b: &DockRequest) -> Ordering {
    b.priority
        .cmp(&a.priority)
        .then_with(|| a.battery_margin_pct.total_cmp(&b.battery_margin_pct))
        .then_with(|| a.soc_pct.total_cmp(&b.soc_pct))
        .then_with(|| a.arrival_sec.total_cmp(&b.arrival_sec))
        .then_with(|| a.drone_id.cmp(&b.drone_id))
}

/// Multi-pad charging dock scheduler with priority+margin queueing and slot tracking.
#[derive(Debug, Clone)]
pub struct DockScheduler {
    config: DockSchedulerConfig,
    pads: Vec<PadSlotState>,
    queue: Vec<DockRequest>,
}

impl DockScheduler {
    /// Creates a new scheduler with `config.pad_count` idle charging pads.
    pub fn new(config: DockSchedulerConfig) -> Result<Self, DockSchedulerError> {
        config.validate()?;
        let pads = (0..config.pad_count)
            .map(|pad_id| PadSlotState { pad_id, occupant: None })
            .collect();
        Ok(Self { config, pads, queue: Vec::new() })
    }

    /// Enqueues a validated request and keeps the waiting queue sorted by urgency.
    pub fn enqueue(&mut self, req: DockRequest) -> Result<(), DockSchedulerError> {
        req.validate()?;
        let in_queue = self.queue.iter().any(|r| r.drone_id == req.drone_id);
        let on_pad = self.pads.iter().any(|p| p.occupant.is_some_and(|o| o.drone_id == req.drone_id));
        if in_queue || on_pad {
            return Err(DockSchedulerError::DuplicateDrone);
        }
        self.queue.push(req);
        self.queue.sort_by(compare_dock_requests);
        Ok(())
    }

    /// Returns the number of drones waiting in the dock queue.
    pub fn queued_len(&self) -> usize {
        self.queue.len()
    }

    /// Returns the ordered waiting queue slice.
    pub fn queue(&self) -> &[DockRequest] {
        &self.queue
    }

    /// Returns the current state of all charging pads.
    pub fn pads(&self) -> &[PadSlotState] {
        &self.pads
    }
}

impl DockScheduler {
    /// Reserves the first idle pad for the highest-urgency queued UAV at `now_sec`.
    pub fn reserve_next(&mut self, now_sec: f64) -> Result<Option<PadReservation>, DockSchedulerError> {
        if !now_sec.is_finite() || now_sec < 0.0 {
            return Err(DockSchedulerError::InvalidTime);
        }
        if self.queue.is_empty() {
            return Ok(None);
        }
        let Some(pad_idx) = self.pads.iter().position(|p| p.occupant.is_none()) else {
            return Ok(None);
        };
        let req = self.queue.remove(0);
        let turnaround = estimate_turnaround_sec(req.soc_pct, &self.config)?;
        let res = PadReservation {
            pad_id: pad_idx,
            drone_id: req.drone_id,
            reserved_until_sec: now_sec + turnaround,
            estimated_turnaround_sec: turnaround,
        };
        self.pads[pad_idx].occupant = Some(res);
        Ok(Some(res))
    }

    /// Assigns all currently idle pads to queued UAVs in urgency order.
    pub fn dispatch_available(&mut self, now_sec: f64) -> Result<Vec<PadReservation>, DockSchedulerError> {
        let mut assigned = Vec::new();
        while let Some(res) = self.reserve_next(now_sec)? {
            assigned.push(res);
        }
        Ok(assigned)
    }
}

impl DockScheduler {
    /// Releases a specific pad slot immediately and returns the departed drone ID.
    pub fn release_pad(&mut self, pad_id: usize) -> Result<u32, DockSchedulerError> {
        let pad = self.pads.get_mut(pad_id).ok_or(DockSchedulerError::PadNotFound)?;
        let res = pad.occupant.take().ok_or(DockSchedulerError::PadIdle)?;
        Ok(res.drone_id)
    }

    /// Releases all pads whose reservation ended at or before `now_sec`.
    pub fn release_completed(&mut self, now_sec: f64) -> Result<Vec<PadReservation>, DockSchedulerError> {
        if !now_sec.is_finite() || now_sec < 0.0 {
            return Err(DockSchedulerError::InvalidTime);
        }
        let mut completed = Vec::new();
        for pad in &mut self.pads {
            if pad.occupant.is_some_and(|r| r.reserved_until_sec <= now_sec) {
                if let Some(res) = pad.occupant.take() {
                    completed.push(res);
                }
            }
        }
        Ok(completed)
    }

    /// Returns `now_sec` if any pad is idle, or the earliest `reserved_until_sec`.
    pub fn earliest_pad_free_sec(&self, now_sec: f64) -> Result<f64, DockSchedulerError> {
        if !now_sec.is_finite() || now_sec < 0.0 {
            return Err(DockSchedulerError::InvalidTime);
        }
        if self.pads.iter().any(|p| p.occupant.is_none()) {
            return Ok(now_sec);
        }
        Ok(self.pads.iter().filter_map(|p| p.occupant.map(|r| r.reserved_until_sec)).fold(f64::INFINITY, f64::min))
    }
}
