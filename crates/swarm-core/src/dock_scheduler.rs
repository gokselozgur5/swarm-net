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

/// Orders critical-margin (<= 0%) requests first, then priority descending,
/// battery margin, SoC, arrival, and drone ID ascending.
pub fn compare_dock_requests(a: &DockRequest, b: &DockRequest) -> Ordering {
    let a_critical = u8::from(a.battery_margin_pct > 0.0);
    let b_critical = u8::from(b.battery_margin_pct > 0.0);
    a_critical
        .cmp(&b_critical)
        .then_with(|| b.priority.cmp(&a.priority))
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
            .map(|pad_id| PadSlotState {
                pad_id,
                occupant: None,
            })
            .collect();
        Ok(Self {
            config,
            pads,
            queue: Vec::new(),
        })
    }

    /// Enqueues a validated request and keeps the waiting queue sorted by urgency.
    pub fn enqueue(&mut self, req: DockRequest) -> Result<(), DockSchedulerError> {
        req.validate()?;
        let in_queue = self.queue.iter().any(|r| r.drone_id == req.drone_id);
        let on_pad = self
            .pads
            .iter()
            .any(|p| p.occupant.is_some_and(|o| o.drone_id == req.drone_id));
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
    pub fn reserve_next(
        &mut self,
        now_sec: f64,
    ) -> Result<Option<PadReservation>, DockSchedulerError> {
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
    pub fn dispatch_available(
        &mut self,
        now_sec: f64,
    ) -> Result<Vec<PadReservation>, DockSchedulerError> {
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
        let pad = self
            .pads
            .get_mut(pad_id)
            .ok_or(DockSchedulerError::PadNotFound)?;
        let res = pad.occupant.take().ok_or(DockSchedulerError::PadIdle)?;
        Ok(res.drone_id)
    }

    /// Releases all pads whose reservation ended at or before `now_sec`.
    pub fn release_completed(
        &mut self,
        now_sec: f64,
    ) -> Result<Vec<PadReservation>, DockSchedulerError> {
        if !now_sec.is_finite() || now_sec < 0.0 {
            return Err(DockSchedulerError::InvalidTime);
        }
        let mut completed = Vec::new();
        for pad in &mut self.pads {
            if pad
                .occupant
                .is_some_and(|r| r.reserved_until_sec <= now_sec)
            {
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
        Ok(self
            .pads
            .iter()
            .filter_map(|p| p.occupant.map(|r| r.reserved_until_sec))
            .fold(f64::INFINITY, f64::min))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn req(
        drone_id: u32,
        priority: DockPriority,
        margin: f64,
        soc: f64,
        arrival: f64,
    ) -> DockRequest {
        DockRequest {
            drone_id,
            soc_pct: soc,
            battery_margin_pct: margin,
            priority,
            arrival_sec: arrival,
        }
    }

    #[test]
    fn rejects_invalid_config_and_requests() {
        let mut bad_cfg = DockSchedulerConfig::default();
        bad_cfg.pad_count = 0;
        assert_eq!(
            DockScheduler::new(bad_cfg).unwrap_err(),
            DockSchedulerError::InvalidConfig
        );
        let mut sched = DockScheduler::new(DockSchedulerConfig::default()).unwrap();
        assert_eq!(
            sched.enqueue(req(1, DockPriority::Normal, 10.0, 105.0, 0.0)),
            Err(DockSchedulerError::InvalidRequest)
        );
        assert_eq!(
            sched.enqueue(req(2, DockPriority::Normal, f64::NAN, 30.0, 0.0)),
            Err(DockSchedulerError::InvalidRequest)
        );
        assert_eq!(
            sched.enqueue(req(3, DockPriority::Normal, 10.0, 30.0, -1.0)),
            Err(DockSchedulerError::InvalidRequest)
        );
    }

    #[test]
    fn estimates_turnaround_with_overheads_and_full_battery() {
        let cfg = DockSchedulerConfig {
            pad_count: 2,
            charge_rate_pct_per_sec: 2.0,
            target_soc_pct: 90.0,
            landing_overhead_sec: 10.0,
            takeoff_overhead_sec: 5.0,
        };
        assert!((estimate_turnaround_sec(50.0, &cfg).unwrap() - 35.0).abs() < 1e-9);
        assert!((estimate_turnaround_sec(95.0, &cfg).unwrap() - 15.0).abs() < 1e-9);
    }

    #[test]
    fn orders_queue_by_priority_then_battery_margin() {
        let mut sched = DockScheduler::new(DockSchedulerConfig::default()).unwrap();
        sched
            .enqueue(req(10, DockPriority::Normal, 18.0, 40.0, 1.0))
            .unwrap();
        sched
            .enqueue(req(11, DockPriority::Normal, 6.0, 35.0, 2.0))
            .unwrap();
        sched
            .enqueue(req(12, DockPriority::High, 20.0, 50.0, 3.0))
            .unwrap();
        sched
            .enqueue(req(13, DockPriority::Emergency, 25.0, 60.0, 4.0))
            .unwrap();
        let ids: Vec<u32> = sched.queue().iter().map(|r| r.drone_id).collect();
        assert_eq!(ids, vec![13, 12, 11, 10]);
    }

    #[test]
    fn dispatches_pads_and_tracks_completion_release() {
        let cfg = DockSchedulerConfig {
            pad_count: 2,
            charge_rate_pct_per_sec: 2.0,
            target_soc_pct: 90.0,
            landing_overhead_sec: 5.0,
            takeoff_overhead_sec: 5.0,
        };
        let mut sched = DockScheduler::new(cfg).unwrap();
        sched
            .enqueue(req(1, DockPriority::Normal, 15.0, 50.0, 0.0))
            .unwrap();
        sched
            .enqueue(req(2, DockPriority::High, 10.0, 70.0, 0.0))
            .unwrap();
        sched
            .enqueue(req(3, DockPriority::Normal, 20.0, 40.0, 1.0))
            .unwrap();
        let assigned = sched.dispatch_available(10.0).unwrap();
        assert_eq!(assigned.len(), 2);
        assert_eq!(assigned[0].drone_id, 2);
        assert_eq!(assigned[1].drone_id, 1);
        assert_eq!(sched.queued_len(), 1);
        assert!((sched.earliest_pad_free_sec(12.0).unwrap() - 30.0).abs() < 1e-9);
        let done = sched.release_completed(30.0).unwrap();
        assert_eq!(done.len(), 1);
        assert_eq!(done[0].drone_id, 2);
        let next = sched.reserve_next(30.0).unwrap().unwrap();
        assert_eq!((next.pad_id, next.drone_id), (0, 3));
    }

    #[test]
    fn rejects_duplicates_and_handles_manual_release_errors() {
        let mut sched = DockScheduler::new(DockSchedulerConfig::default()).unwrap();
        sched
            .enqueue(req(7, DockPriority::Normal, 10.0, 50.0, 0.0))
            .unwrap();
        assert_eq!(
            sched.enqueue(req(7, DockPriority::High, 5.0, 20.0, 1.0)),
            Err(DockSchedulerError::DuplicateDrone)
        );
        sched.reserve_next(0.0).unwrap();
        assert_eq!(
            sched.enqueue(req(7, DockPriority::High, 5.0, 20.0, 2.0)),
            Err(DockSchedulerError::DuplicateDrone)
        );
        assert_eq!(sched.release_pad(0), Ok(7));
        assert_eq!(sched.release_pad(0), Err(DockSchedulerError::PadIdle));
        assert_eq!(sched.release_pad(9), Err(DockSchedulerError::PadNotFound));
    }

    #[test]
    fn prioritizes_at_or_below_reserve_over_higher_priority_tiers() {
        let cfg = DockSchedulerConfig {
            pad_count: 1,
            ..DockSchedulerConfig::default()
        };
        let mut sched = DockScheduler::new(cfg).unwrap();
        sched
            .enqueue(req(1, DockPriority::High, 45.0, 60.0, 0.0))
            .unwrap();
        sched
            .enqueue(req(2, DockPriority::Normal, -5.0, 10.0, 1.0))
            .unwrap();
        sched
            .enqueue(req(3, DockPriority::Normal, 0.0, 15.0, 2.0))
            .unwrap();
        sched
            .enqueue(req(4, DockPriority::Emergency, 20.0, 50.0, 3.0))
            .unwrap();
        let ids: Vec<u32> = sched.queue().iter().map(|r| r.drone_id).collect();
        assert_eq!(ids, vec![2, 3, 4, 1]);
        let res = sched.reserve_next(0.0).unwrap().unwrap();
        assert_eq!(res.drone_id, 2);
    }
}
