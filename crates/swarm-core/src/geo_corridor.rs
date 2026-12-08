//! 3D airspace corridor and time-slot reservation primitives.

use crate::vec3::Vec3;

/// Errors returned by 3D corridor reservation and conflict resolution.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum GeoCorridorError {
    InvalidCorridor(&'static str),
    InvalidTimeSlot,
    InvalidShiftConfig,
    DuplicateReservation(String),
    ConflictingReservation(String),
    ReservationNotFound(String),
    NoFeasibleShift,
}

/// Half-open reservation time interval `[start_s, end_s)` in seconds.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TimeSlot {
    pub start_s: f64,
    pub end_s: f64,
}

impl TimeSlot {
    pub fn new(start_s: f64, end_s: f64) -> Result<Self, GeoCorridorError> {
        if !start_s.is_finite() || !end_s.is_finite() || start_s >= end_s {
            return Err(GeoCorridorError::InvalidTimeSlot);
        }
        Ok(Self { start_s, end_s })
    }

    pub fn overlap_window(&self, other: &Self) -> Option<(f64, f64)> {
        let s = self.start_s.max(other.start_s);
        let e = self.end_s.min(other.end_s);
        if s < e {
            Some((s, e))
        } else {
            None
        }
    }

    pub fn shifted(&self, delta_s: f64) -> Self {
        Self {
            start_s: self.start_s + delta_s,
            end_s: self.end_s + delta_s,
        }
    }
}

/// 3D cylindrical airspace corridor bounded by an altitude envelope.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GeoCorridor {
    pub start: Vec3,
    pub end: Vec3,
    pub radius_m: f64,
    pub min_alt_m: f64,
    pub max_alt_m: f64,
}

fn is_finite_vec3(v: Vec3) -> bool {
    v.x.is_finite() && v.y.is_finite() && v.z.is_finite()
}

impl GeoCorridor {
    pub fn validate(&self) -> Result<(), GeoCorridorError> {
        if !is_finite_vec3(self.start) || !is_finite_vec3(self.end) {
            return Err(GeoCorridorError::InvalidCorridor(
                "endpoints must be finite",
            ));
        }
        if !self.radius_m.is_finite() || self.radius_m <= 0.0 {
            return Err(GeoCorridorError::InvalidCorridor(
                "radius_m must be positive",
            ));
        }
        if !self.min_alt_m.is_finite()
            || !self.max_alt_m.is_finite()
            || self.min_alt_m >= self.max_alt_m
        {
            return Err(GeoCorridorError::InvalidCorridor("invalid altitude bounds"));
        }
        Ok(())
    }

    pub fn shifted_altitude(&self, delta_m: f64) -> Self {
        let mut next = *self;
        next.start.z += delta_m;
        next.end.z += delta_m;
        next.min_alt_m += delta_m;
        next.max_alt_m += delta_m;
        next
    }

    pub fn contains_point(&self, point: Vec3) -> Result<bool, GeoCorridorError> {
        self.validate()?;
        if !is_finite_vec3(point) || point.z < self.min_alt_m || point.z > self.max_alt_m {
            return Ok(false);
        }
        Ok(point_to_segment_distance_3d(point, self.start, self.end) <= self.radius_m)
    }
}

/// Computes the Euclidean distance from `point` to 3D segment `[start, end]`.
pub fn point_to_segment_distance_3d(point: Vec3, start: Vec3, end: Vec3) -> f64 {
    let seg = end.sub(start);
    let len_sq = seg.dot(seg);
    if len_sq <= 1e-12 {
        return point.sub(start).norm();
    }
    let t = (point.sub(start).dot(seg) / len_sq).clamp(0.0, 1.0);
    point.sub(start.add(seg.scale(t))).norm()
}

/// Computes the minimum Euclidean distance between two 3D segments `[a0, a1]` and `[b0, b1]`.
pub fn segment_to_segment_distance_3d(a0: Vec3, a1: Vec3, b0: Vec3, b1: Vec3) -> f64 {
    let (d1, d2, r) = (a1.sub(a0), b1.sub(b0), a0.sub(b0));
    let (a, e, f) = (d1.dot(d1), d2.dot(d2), d2.dot(r));
    let (mut s, mut t) = (0.0, 0.0);
    if a <= 1e-12 && e <= 1e-12 {
        return r.norm();
    } else if a <= 1e-12 {
        t = (f / e).clamp(0.0, 1.0);
    } else {
        let c = d1.dot(r);
        if e <= 1e-12 {
            s = (-c / a).clamp(0.0, 1.0);
        } else {
            let (b, denom) = (d1.dot(d2), a * e - d1.dot(d2).powi(2));
            s = if denom > 1e-12 {
                ((b * f - c * e) / denom).clamp(0.0, 1.0)
            } else {
                0.0
            };
            t = (b * s + f) / e;
            if t < 0.0 {
                (t, s) = (0.0, (-c / a).clamp(0.0, 1.0));
            } else if t > 1.0 {
                (t, s) = (1.0, ((b - c) / a).clamp(0.0, 1.0));
            }
        }
    }
    a0.add(d1.scale(s)).sub(b0.add(d2.scale(t))).norm()
}

/// Active reservation pairing a 3D corridor with a time window.
#[derive(Debug, Clone, PartialEq)]
pub struct CorridorReservation {
    pub id: String,
    pub corridor: GeoCorridor,
    pub slot: TimeSlot,
}

/// Detected spatial-temporal overlap against an existing corridor reservation.
#[derive(Debug, Clone, PartialEq)]
pub struct CorridorConflict {
    pub existing_id: String,
    pub overlap_start_s: f64,
    pub overlap_end_s: f64,
    pub clearance_gap_m: f64,
}

/// Registry managing 3D corridor time-slot reservations and conflict detection.
#[derive(Debug, Default, Clone)]
pub struct GeoCorridorRegistry {
    reservations: Vec<CorridorReservation>,
}

impl GeoCorridorRegistry {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn reservations(&self) -> &[CorridorReservation] {
        &self.reservations
    }

    pub fn reserve(&mut self, res: CorridorReservation) -> Result<(), GeoCorridorError> {
        res.corridor.validate()?;
        TimeSlot::new(res.slot.start_s, res.slot.end_s)?;
        if self.reservations.iter().any(|r| r.id == res.id) {
            return Err(GeoCorridorError::DuplicateReservation(res.id));
        }
        if let Some(conflict) = self.detect_conflicts(&res)?.into_iter().next() {
            return Err(GeoCorridorError::ConflictingReservation(
                conflict.existing_id,
            ));
        }
        self.reservations.push(res);
        Ok(())
    }

    pub fn release(&mut self, id: &str) -> Result<CorridorReservation, GeoCorridorError> {
        let idx = self
            .reservations
            .iter()
            .position(|r| r.id == id)
            .ok_or_else(|| GeoCorridorError::ReservationNotFound(id.to_string()))?;
        Ok(self.reservations.remove(idx))
    }

    pub fn detect_conflicts(
        &self,
        candidate: &CorridorReservation,
    ) -> Result<Vec<CorridorConflict>, GeoCorridorError> {
        candidate.corridor.validate()?;
        TimeSlot::new(candidate.slot.start_s, candidate.slot.end_s)?;
        let mut conflicts = Vec::new();
        for r in self.reservations.iter().filter(|r| r.id != candidate.id) {
            let Some((overlap_start_s, overlap_end_s)) = candidate.slot.overlap_window(&r.slot)
            else {
                continue;
            };
            if candidate.corridor.min_alt_m > r.corridor.max_alt_m
                || r.corridor.min_alt_m > candidate.corridor.max_alt_m
            {
                continue;
            }
            let dist = segment_to_segment_distance_3d(
                candidate.corridor.start,
                candidate.corridor.end,
                r.corridor.start,
                r.corridor.end,
            );
            let clearance_gap_m = dist - (candidate.corridor.radius_m + r.corridor.radius_m);
            if clearance_gap_m <= 0.0 {
                conflicts.push(CorridorConflict {
                    existing_id: r.id.clone(),
                    overlap_start_s,
                    overlap_end_s,
                    clearance_gap_m,
                });
            }
        }
        Ok(conflicts)
    }
}

/// Search bounds for resolving corridor conflicts via altitude or time shifts.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ShiftConfig {
    pub altitude_step_m: f64,
    pub max_altitude_steps: usize,
    pub time_step_s: f64,
    pub max_time_steps: usize,
    pub min_altitude_m: f64,
    pub max_altitude_m: f64,
}

impl Default for ShiftConfig {
    fn default() -> Self {
        Self {
            altitude_step_m: 15.0,
            max_altitude_steps: 4,
            time_step_s: 10.0,
            max_time_steps: 12,
            min_altitude_m: 10.0,
            max_altitude_m: 150.0,
        }
    }
}

/// Suggested altitude or time adjustment that clears all corridor conflicts.
#[derive(Debug, Clone, PartialEq)]
pub struct ShiftSuggestion {
    pub altitude_delta_m: f64,
    pub time_delta_s: f64,
    pub adjusted: CorridorReservation,
}

impl ShiftConfig {
    pub fn validate(&self) -> Result<(), GeoCorridorError> {
        let valid = self.altitude_step_m.is_finite()
            && self.altitude_step_m > 0.0
            && self.time_step_s.is_finite()
            && self.time_step_s > 0.0
            && self.min_altitude_m.is_finite()
            && self.max_altitude_m.is_finite()
            && self.min_altitude_m < self.max_altitude_m;
        if valid {
            Ok(())
        } else {
            Err(GeoCorridorError::InvalidShiftConfig)
        }
    }
}

impl GeoCorridorRegistry {
    pub fn suggest_shift(
        &self,
        candidate: &CorridorReservation,
        cfg: &ShiftConfig,
    ) -> Result<ShiftSuggestion, GeoCorridorError> {
        cfg.validate()?;
        if self.detect_conflicts(candidate)?.is_empty() {
            return Ok(ShiftSuggestion {
                altitude_delta_m: 0.0,
                time_delta_s: 0.0,
                adjusted: candidate.clone(),
            });
        }
        for step in 1..=cfg.max_altitude_steps {
            for sign in [1.0, -1.0] {
                let dz = sign * (step as f64) * cfg.altitude_step_m;
                let shifted = candidate.corridor.shifted_altitude(dz);
                if shifted.min_alt_m >= cfg.min_altitude_m
                    && shifted.max_alt_m <= cfg.max_altitude_m
                {
                    let cand = CorridorReservation {
                        id: candidate.id.clone(),
                        corridor: shifted,
                        slot: candidate.slot,
                    };
                    if self.detect_conflicts(&cand)?.is_empty() {
                        return Ok(ShiftSuggestion {
                            altitude_delta_m: dz,
                            time_delta_s: 0.0,
                            adjusted: cand,
                        });
                    }
                }
            }
        }
        for step in 1..=cfg.max_time_steps {
            let dt = (step as f64) * cfg.time_step_s;
            let cand = CorridorReservation {
                id: candidate.id.clone(),
                corridor: candidate.corridor,
                slot: candidate.slot.shifted(dt),
            };
            if self.detect_conflicts(&cand)?.is_empty() {
                return Ok(ShiftSuggestion {
                    altitude_delta_m: 0.0,
                    time_delta_s: dt,
                    adjusted: cand,
                });
            }
        }
        Err(GeoCorridorError::NoFeasibleShift)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn res(
        id: &str,
        y: f64,
        z: f64,
        min_z: f64,
        max_z: f64,
        t0: f64,
        t1: f64,
    ) -> CorridorReservation {
        CorridorReservation {
            id: id.to_string(),
            corridor: GeoCorridor {
                start: Vec3::new(0.0, y, z),
                end: Vec3::new(100.0, y, z),
                radius_m: 10.0,
                min_alt_m: min_z,
                max_alt_m: max_z,
            },
            slot: TimeSlot::new(t0, t1).expect("valid slot"),
        }
    }

    #[test]
    fn test_segment_distance_and_containment() {
        let r = res("c1", 0.0, 50.0, 40.0, 60.0, 0.0, 30.0);
        assert!(
            (point_to_segment_distance_3d(
                Vec3::new(50.0, 3.0, 54.0),
                r.corridor.start,
                r.corridor.end
            ) - 5.0)
                .abs()
                < 1e-9
        );
        assert!(r
            .corridor
            .contains_point(Vec3::new(25.0, 6.0, 58.0))
            .unwrap());
        assert!(!r
            .corridor
            .contains_point(Vec3::new(25.0, 11.0, 50.0))
            .unwrap());
        assert!(!r
            .corridor
            .contains_point(Vec3::new(25.0, 0.0, 65.0))
            .unwrap());
        assert!(matches!(
            TimeSlot::new(10.0, 10.0),
            Err(GeoCorridorError::InvalidTimeSlot)
        ));
    }

    #[test]
    fn test_time_slot_conflict_detection_and_release() {
        let mut reg = GeoCorridorRegistry::new();
        reg.reserve(res("a", 0.0, 50.0, 40.0, 60.0, 0.0, 20.0))
            .unwrap();
        let conflicts = reg
            .detect_conflicts(&res("b", 12.0, 50.0, 40.0, 60.0, 10.0, 30.0))
            .unwrap();
        assert_eq!(conflicts.len(), 1);
        assert!(reg
            .reserve(res("b", 12.0, 50.0, 40.0, 60.0, 10.0, 30.0))
            .is_err());
        assert_eq!(reg.reservations().len(), 1);
        assert_eq!(
            (conflicts[0].overlap_start_s, conflicts[0].overlap_end_s),
            (10.0, 20.0)
        );
        assert!(conflicts[0].clearance_gap_m < 0.0);
        assert!(reg
            .detect_conflicts(&res("adj", 0.0, 50.0, 40.0, 60.0, 20.0, 40.0))
            .unwrap()
            .is_empty());
        assert!(reg
            .detect_conflicts(&res("high", 0.0, 80.0, 70.0, 90.0, 0.0, 20.0))
            .unwrap()
            .is_empty());
        assert!(reg
            .detect_conflicts(&res("far", 30.0, 50.0, 40.0, 60.0, 0.0, 20.0))
            .unwrap()
            .is_empty());
        reg.release("a").unwrap();
        assert!(reg
            .detect_conflicts(&res("b", 12.0, 50.0, 40.0, 60.0, 10.0, 30.0))
            .unwrap()
            .is_empty());
    }

    #[test]
    fn test_altitude_time_shift_and_skew_segment_distance() {
        let skew = segment_to_segment_distance_3d(
            Vec3::new(0.0, 0.0, 10.0),
            Vec3::new(10.0, 0.0, 10.0),
            Vec3::new(5.0, -5.0, 17.0),
            Vec3::new(5.0, 5.0, 17.0),
        );
        assert!((skew - 7.0).abs() < 1e-9);
        let mut reg = GeoCorridorRegistry::new();
        reg.reserve(res("a", 0.0, 50.0, 40.0, 60.0, 0.0, 20.0))
            .unwrap();
        let cand = res("b", 5.0, 50.0, 40.0, 60.0, 5.0, 25.0);
        let alt_shift = reg.suggest_shift(&cand, &ShiftConfig::default()).unwrap();
        assert!(alt_shift.altitude_delta_m.abs() > 0.0 && alt_shift.time_delta_s == 0.0);
        assert!(reg
            .detect_conflicts(&alt_shift.adjusted)
            .unwrap()
            .is_empty());
        let time_cfg = ShiftConfig {
            max_altitude_steps: 0,
            time_step_s: 15.0,
            max_time_steps: 2,
            ..ShiftConfig::default()
        };
        let time_shift = reg.suggest_shift(&cand, &time_cfg).unwrap();
        assert_eq!(
            (time_shift.altitude_delta_m, time_shift.time_delta_s),
            (0.0, 15.0)
        );
        assert!(reg
            .detect_conflicts(&time_shift.adjusted)
            .unwrap()
            .is_empty());
        let tight = ShiftConfig {
            max_altitude_steps: 0,
            max_time_steps: 0,
            ..ShiftConfig::default()
        };
        assert_eq!(
            reg.suggest_shift(&cand, &tight),
            Err(GeoCorridorError::NoFeasibleShift)
        );
    }
}
