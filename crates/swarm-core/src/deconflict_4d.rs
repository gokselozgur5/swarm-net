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

impl DeconflictConfig {
    /// Validates finite positive separation/sample step, and shift parameters when required.
    pub fn validate(&self, require_shift: bool) -> Result<(), DeconflictError> {
        if !(self.min_separation_m.is_finite() && self.min_separation_m > 0.0)
            || !(self.sample_dt_s.is_finite() && self.sample_dt_s > 0.0)
        {
            return Err(DeconflictError::InvalidConfig(
                "separation and sample_dt must be finite and positive",
            ));
        }
        if require_shift
            && (!(self.shift_step_s.is_finite() && self.shift_step_s > 0.0) || self.max_shifts == 0)
        {
            return Err(DeconflictError::InvalidConfig(
                "shift_step_s and max_shifts must be finite and positive",
            ));
        }
        Ok(())
    }
}

impl Trajectory4D {
    /// Validates that the trajectory is non-empty, finite, and time-ordered.
    pub fn validate(&self) -> Result<(), DeconflictError> {
        if self.waypoints.is_empty() {
            return Err(DeconflictError::EmptyTrajectory(self.id.clone()));
        }
        for w in &self.waypoints {
            if !(w.time_s.is_finite()
                && w.pos.x.is_finite()
                && w.pos.y.is_finite()
                && w.pos.z.is_finite())
            {
                return Err(DeconflictError::InvalidConfig(
                    "waypoint time and position must be finite",
                ));
            }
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
        if !(time_s >= first.time_s && time_s <= last.time_s) {
            return None;
        }
        for w in self.waypoints.windows(2) {
            if time_s <= w[1].time_s {
                let dt = w[1].time_s - w[0].time_s;
                let alpha = if dt <= 0.0 {
                    0.0
                } else {
                    (time_s - w[0].time_s) / dt
                };
                return Some(w[0].pos.add(w[1].pos.sub(w[0].pos).scale(alpha)));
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
    cfg.validate(false)?;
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
    let span = t_end - t_start;
    if t_start > t_end || !span.is_finite() {
        return None;
    }
    let steps = (span / cfg.sample_dt_s).floor() as usize;
    let mut best: Option<Conflict4D> = None;
    let mut sample = |t: f64| {
        if let (Some(pa), Some(pb)) = (a.position_at(t), b.position_at(t)) {
            let d = pa.sub(pb).norm();
            if d < cfg.min_separation_m && best.as_ref().is_none_or(|c| d < c.distance_m) {
                best = Some(Conflict4D {
                    traj_a: a.id.clone(),
                    traj_b: b.id.clone(),
                    time_s: t,
                    distance_m: d,
                });
            }
        }
    };
    for k in 0..=steps {
        sample((t_start + (k as f64) * cfg.sample_dt_s).min(t_end));
    }
    sample(t_end);
    best
}

/// Resolves 4D conflicts by shifting later trajectories in time.
pub fn deconflict_trajectories(
    trajectories: &[Trajectory4D],
    cfg: DeconflictConfig,
) -> Result<Vec<Trajectory4D>, DeconflictError> {
    cfg.validate(true)?;
    let mut resolved = trajectories.to_vec();
    for t in &resolved {
        t.validate()?;
    }
    for i in 1..resolved.len() {
        let mut shifts = 0;
        while let Some(conflict) = resolved[..i]
            .iter()
            .find_map(|prev| pair_conflict(prev, &resolved[i], cfg))
        {
            if shifts >= cfg.max_shifts {
                return Err(DeconflictError::UnresolvableConflict(
                    conflict.traj_a,
                    conflict.traj_b,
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

#[cfg(test)]
mod tests {
    use super::*;

    fn wp(x: f64, y: f64, z: f64, t: f64) -> Waypoint4D {
        Waypoint4D {
            pos: Vec3::new(x, y, z),
            time_s: t,
        }
    }

    #[test]
    fn detects_and_resolves_crossing_trajectories() {
        let cfg = DeconflictConfig {
            min_separation_m: 5.0,
            sample_dt_s: 0.5,
            shift_step_s: 2.0,
            max_shifts: 10,
        };
        let t1 = Trajectory4D {
            id: "uav-1".into(),
            waypoints: vec![wp(0.0, 0.0, 10.0, 0.0), wp(10.0, 0.0, 10.0, 10.0)],
        };
        let t2 = Trajectory4D {
            id: "uav-2".into(),
            waypoints: vec![wp(5.0, -5.0, 10.0, 0.0), wp(5.0, 5.0, 10.0, 10.0)],
        };
        let conflicts = detect_conflicts(&[t1.clone(), t2.clone()], cfg).unwrap();
        assert_eq!(conflicts.len(), 1);
        assert!(conflicts[0].distance_m < 5.0);
        let resolved = deconflict_trajectories(&[t1, t2], cfg).unwrap();
        assert!(detect_conflicts(&resolved, cfg).unwrap().is_empty());
    }

    #[test]
    fn rejects_empty_and_unsorted_trajectories() {
        let cfg = DeconflictConfig {
            min_separation_m: 5.0,
            sample_dt_s: 0.5,
            shift_step_s: 1.0,
            max_shifts: 5,
        };
        let empty = Trajectory4D {
            id: "e".into(),
            waypoints: vec![],
        };
        assert_eq!(
            detect_conflicts(&[empty], cfg),
            Err(DeconflictError::EmptyTrajectory("e".into()))
        );
        let unsorted = Trajectory4D {
            id: "u".into(),
            waypoints: vec![wp(0.0, 0.0, 0.0, 5.0), wp(1.0, 0.0, 0.0, 2.0)],
        };
        assert_eq!(
            detect_conflicts(&[unsorted], cfg),
            Err(DeconflictError::UnsortedTimestamps("u".into()))
        );
    }

    #[test]
    fn rejects_invalid_config_and_non_finite_waypoints() {
        let mk = |sep, dt, shift| DeconflictConfig {
            min_separation_m: sep,
            sample_dt_s: dt,
            shift_step_s: shift,
            max_shifts: 5,
        };
        let t1 = Trajectory4D {
            id: "uav-1".into(),
            waypoints: vec![wp(0.0, 0.0, 10.0, 0.0), wp(10.0, 0.0, 10.0, 10.0)],
        };
        for c in [
            mk(0.0, 0.5, 1.0),
            mk(f64::NAN, 0.5, 1.0),
            mk(5.0, 0.0, 1.0),
            mk(5.0, -0.5, 1.0),
            mk(5.0, f64::NAN, 1.0),
            mk(5.0, 0.5, f64::NAN),
        ] {
            assert!(matches!(
                deconflict_trajectories(std::slice::from_ref(&t1), c),
                Err(DeconflictError::InvalidConfig(_))
            ));
        }
        assert!(matches!(
            detect_conflicts(&[t1], mk(f64::NAN, 0.5, 1.0)),
            Err(DeconflictError::InvalidConfig(_))
        ));
        for wps in [
            vec![wp(0.0, 0.0, 10.0, 0.0), wp(0.0, 0.0, 10.0, f64::INFINITY)],
            vec![
                wp(0.0, 0.0, 10.0, f64::NEG_INFINITY),
                wp(0.0, 0.0, 10.0, 0.0),
            ],
            vec![wp(f64::NAN, 0.0, 10.0, 0.0)],
        ] {
            let tr = Trajectory4D {
                id: "bad".into(),
                waypoints: wps,
            };
            assert!(tr.validate().is_err());
        }
    }

    #[test]
    fn unresolvable_conflict_names_actual_earlier_trajectory() {
        let cfg = DeconflictConfig {
            min_separation_m: 5.0,
            sample_dt_s: 0.5,
            shift_step_s: 1.0,
            max_shifts: 3,
        };
        let hover = Trajectory4D {
            id: "hover".into(),
            waypoints: vec![wp(0.0, 0.0, 10.0, 0.0), wp(0.0, 0.0, 10.0, 1000.0)],
        };
        let far = Trajectory4D {
            id: "far".into(),
            waypoints: vec![wp(500.0, 500.0, 10.0, 0.0), wp(600.0, 500.0, 10.0, 10.0)],
        };
        let crosser = Trajectory4D {
            id: "crosser".into(),
            waypoints: vec![wp(-50.0, 0.0, 10.0, 0.0), wp(50.0, 0.0, 10.0, 10.0)],
        };
        let err = deconflict_trajectories(&[hover, far, crosser], cfg).unwrap_err();
        assert_eq!(
            err,
            DeconflictError::UnresolvableConflict("hover".into(), "crosser".into())
        );
    }

    #[test]
    fn shared_end_time_conflict_detected_with_non_binary_dt() {
        let cfg = DeconflictConfig {
            min_separation_m: 5.0,
            sample_dt_s: 0.1,
            shift_step_s: 0.5,
            max_shifts: 4,
        };
        let a = Trajectory4D {
            id: "a".into(),
            waypoints: vec![wp(-20.0, 0.0, 0.0, 0.0), wp(0.0, 0.0, 0.0, 0.3)],
        };
        let b = Trajectory4D {
            id: "b".into(),
            waypoints: vec![wp(20.0, 0.0, 0.0, 0.0), wp(0.0, 0.0, 0.0, 0.3)],
        };
        let conflicts = detect_conflicts(&[a, b], cfg).unwrap();
        assert_eq!(conflicts.len(), 1);
        assert!((conflicts[0].time_s - 0.3).abs() < 1e-9);
        assert!(conflicts[0].distance_m < 1e-9);
    }

    #[test]
    fn position_at_returns_none_for_nan() {
        let traj = Trajectory4D {
            id: "nan-test".into(),
            waypoints: vec![wp(0.0, 0.0, 0.0, 0.0), wp(10.0, 0.0, 0.0, 10.0)],
        };
        assert_eq!(traj.position_at(f64::NAN), None);
    }
}
