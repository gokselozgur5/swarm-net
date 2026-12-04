//! 4D (x, y, z, t) spatial-temporal trajectory deconfliction.

use crate::vec3::Vec3;

/// A 4D waypoint with 3D position and timestamp in seconds.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Waypoint4D {
    pub pos: Vec3,
    pub time_s: f64,
}

/// A named 4D trajectory consisting of time-ordered waypoints.
#[derive(Debug, Clone, PartialEq)]
pub struct Trajectory4D {
    pub id: String,
    pub waypoints: Vec<Waypoint4D>,
}

/// Detected spatial-temporal conflict between two trajectories.
#[derive(Debug, Clone, PartialEq)]
pub struct Conflict4D {
    pub traj_a: String,
    pub traj_b: String,
    pub time_s: f64,
    pub distance_m: f64,
}

/// Configuration for 4D deconfliction checks and resolution.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DeconflictConfig {
    pub min_separation_m: f64,
    pub sample_dt_s: f64,
    pub shift_step_s: f64,
    pub max_shifts: usize,
}

/// Errors returned by 4D deconfliction operations.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum DeconflictError {
    InvalidConfig(&'static str),
    EmptyTrajectory(String),
    UnsortedTimestamps(String),
    UnresolvableConflict(String, String),
}

impl Trajectory4D {
    /// Validates that the trajectory is non-empty and strictly time-ordered.
    pub fn validate(&self) -> Result<(), DeconflictError> {
        if self.waypoints.is_empty() {
            return Err(DeconflictError::EmptyTrajectory(self.id.clone()));
        }
        for w in self.waypoints.windows(2) {
            if w[1].time_s < w[0].time_s {
                return Err(DeconflictError::UnsortedTimestamps(self.id.clone()));
            }
        }
        Ok(())
    }

    /// Linearly interpolates position at `time_s`, returning `None` outside `[t_start, t_end]`.
    pub fn position_at(&self, time_s: f64) -> Option<Vec3> {
        let first = self.waypoints.first()?;
        let last = self.waypoints.last()?;
        if time_s < first.time_s || time_s > last.time_s {
            return None;
        }
        for w in self.waypoints.windows(2) {
            if time_s <= w[1].time_s {
                let dt = w[1].time_s - w[0].time_s;
                let alpha = if dt <= 0.0 { 0.0 } else { (time_s - w[0].time_s) / dt };
                return Some(w[0].pos + (w[1].pos - w[0].pos) * alpha);
            }
        }
        Some(last.pos)
    }
}

/// Detects all pairwise 4D conflicts across trajectories.
pub fn detect_conflicts(
    trajectories: &[Trajectory4D],
    cfg: DeconflictConfig,
) -> Result<Vec<Conflict4D>, DeconflictError> {
    if cfg.min_separation_m <= 0.0 || cfg.sample_dt_s <= 0.0 {
        return Err(DeconflictError::InvalidConfig("separation and sample_dt must be positive"));
    }
    for t in trajectories {
        t.validate()?;
    }
    let mut conflicts = Vec::new();
    for i in 0..trajectories.len() {
        for j in (i + 1)..trajectories.len() {
            if let Some(c) = pair_conflict(&trajectories[i], &trajectories[j], cfg) {
                conflicts.push(c);
            }
        }
    }
    Ok(conflicts)
}

fn pair_conflict(a: &Trajectory4D, b: &Trajectory4D, cfg: DeconflictConfig) -> Option<Conflict4D> {
    let t_start = a.waypoints.first()?.time_s.max(b.waypoints.first()?.time_s);
    let t_end = a.waypoints.last()?.time_s.min(b.waypoints.last()?.time_s);
    if t_start > t_end {
        return None;
    }
    let mut best: Option<Conflict4D> = None;
    let mut t = t_start;
    while t <= t_end + 1e-9 {
        if let (Some(pa), Some(pb)) = (a.position_at(t), b.position_at(t)) {
            let d = (pa - pb).norm();
            if d < cfg.min_separation_m && best.as_ref().is_none_or(|c| d < c.distance_m) {
                best = Some(Conflict4D { traj_a: a.id.clone(), traj_b: b.id.clone(), time_s: t, distance_m: d });
            }
        }
        t += cfg.sample_dt_s;
    }
    best
}

/// Resolves 4D conflicts by shifting later trajectories in time.
pub fn deconflict_trajectories(
    trajectories: &[Trajectory4D],
    cfg: DeconflictConfig,
) -> Result<Vec<Trajectory4D>, DeconflictError> {
    if cfg.shift_step_s <= 0.0 || cfg.max_shifts == 0 {
        return Err(DeconflictError::InvalidConfig("shift_step_s and max_shifts must be positive"));
    }
    let mut resolved = trajectories.to_vec();
    for t in &resolved {
        t.validate()?;
    }
    for i in 1..resolved.len() {
        let mut shifts = 0;
        while resolved[..i].iter().any(|prev| pair_conflict(prev, &resolved[i], cfg).is_some()) {
            if shifts >= cfg.max_shifts {
                return Err(DeconflictError::UnresolvableConflict(
                    resolved[i - 1].id.clone(),
                    resolved[i].id.clone(),
                ));
            }
            for w in &mut resolved[i].waypoints {
                w.time_s += cfg.shift_step_s;
            }
            shifts += 1;
        }
    }
    Ok(resolved)
}
