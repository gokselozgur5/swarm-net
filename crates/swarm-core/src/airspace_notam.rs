//! Dynamic NOTAM and TFR time-windowed 3D geofence primitives.

use crate::vec3::Vec3;

/// Errors returned by NOTAM validation and airspace queries.
#[derive(Debug, Clone, PartialEq)]
pub enum NotamError {
    EmptyId,
    InvalidTimeWindow,
    InvalidGeometry,
    InvalidMargin,
    NonFiniteInput,
    DuplicateNotice(String),
    NoticeNotFound(String),
    NoClearDetour,
}

/// Restriction severity associated with a dynamic NOTAM/TFR notice.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum NotamSeverity {
    Advisory,
    Restricted,
    Prohibited,
}

/// Active UTC epoch window `[start_epoch_s, end_epoch_s]`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TimeWindow {
    pub start_epoch_s: f64,
    pub end_epoch_s: f64,
}

impl TimeWindow {
    pub fn new(start_epoch_s: f64, end_epoch_s: f64) -> Result<Self, NotamError> {
        if !start_epoch_s.is_finite() || !end_epoch_s.is_finite() || start_epoch_s >= end_epoch_s {
            return Err(NotamError::InvalidTimeWindow);
        }
        Ok(Self {
            start_epoch_s,
            end_epoch_s,
        })
    }

    pub fn is_active_at(&self, epoch_s: f64) -> bool {
        epoch_s.is_finite() && epoch_s >= self.start_epoch_s && epoch_s <= self.end_epoch_s
    }
}

/// 3D Temporary Flight Restriction volume shape.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum TfrVolume {
    Cylinder {
        center: Vec3,
        radius_m: f64,
        min_alt_m: f64,
        max_alt_m: f64,
    },
    Box3d {
        min: Vec3,
        max: Vec3,
    },
}

/// Time-windowed NOTAM / TFR restriction entry.
#[derive(Debug, Clone, PartialEq)]
pub struct NotamNotice {
    pub id: String,
    pub severity: NotamSeverity,
    pub window: TimeWindow,
    pub volume: TfrVolume,
    pub reason: String,
}

/// Deterministic bypass advisory when a segment conflicts with an active TFR.
#[derive(Debug, Clone, PartialEq)]
pub struct RerouteAdvisory {
    pub notice_id: String,
    pub severity: NotamSeverity,
    pub entry_t: f64,
    pub waypoint: Vec3,
    pub climb_alt_m: Option<f64>,
}

fn vec3_finite(v: Vec3) -> bool {
    v.x.is_finite() && v.y.is_finite() && v.z.is_finite()
}

impl TfrVolume {
    /// Validate finite coordinates and positive volume extent.
    pub fn validate(&self) -> Result<(), NotamError> {
        match *self {
            Self::Cylinder {
                center,
                radius_m,
                min_alt_m,
                max_alt_m,
            } => {
                if !vec3_finite(center)
                    || !radius_m.is_finite()
                    || !min_alt_m.is_finite()
                    || !max_alt_m.is_finite()
                {
                    return Err(NotamError::NonFiniteInput);
                }
                if radius_m <= 0.0 || min_alt_m >= max_alt_m {
                    return Err(NotamError::InvalidGeometry);
                }
                Ok(())
            }
            Self::Box3d { min, max } => {
                if !vec3_finite(min) || !vec3_finite(max) {
                    return Err(NotamError::NonFiniteInput);
                }
                if min.x >= max.x || min.y >= max.y || min.z >= max.z {
                    return Err(NotamError::InvalidGeometry);
                }
                Ok(())
            }
        }
    }

    /// Return true if `point` lies inside or on the volume inflated by `margin_m`.
    pub fn contains_point(&self, point: Vec3, margin_m: f64) -> bool {
        let m = margin_m.max(0.0);
        match *self {
            Self::Cylinder {
                center,
                radius_m,
                min_alt_m,
                max_alt_m,
            } => {
                let dx = point.x - center.x;
                let dy = point.y - center.y;
                let r = radius_m + m;
                dx * dx + dy * dy <= r * r && point.z >= min_alt_m - m && point.z <= max_alt_m + m
            }
            Self::Box3d { min, max } => {
                point.x >= min.x - m
                    && point.x <= max.x + m
                    && point.y >= min.y - m
                    && point.y <= max.y + m
                    && point.z >= min.z - m
                    && point.z <= max.z + m
            }
        }
    }
}

fn clip_slab(p0: f64, d: f64, lo: f64, hi: f64, t0: &mut f64, t1: &mut f64) -> bool {
    if d.abs() <= 1e-12 {
        return p0 >= lo && p0 <= hi;
    }
    let inv = 1.0 / d;
    let (mut a, mut b) = ((lo - p0) * inv, (hi - p0) * inv);
    if a > b {
        core::mem::swap(&mut a, &mut b);
    }
    *t0 = t0.max(a);
    *t1 = t1.min(b);
    *t0 <= *t1
}

fn segment_intersects_cylinder(
    a: Vec3,
    b: Vec3,
    c: Vec3,
    r: f64,
    min_z: f64,
    max_z: f64,
    m: f64,
) -> Option<f64> {
    let (mut t0, mut t1) = (0.0_f64, 1.0_f64);
    if !clip_slab(a.z, b.z - a.z, min_z - m, max_z + m, &mut t0, &mut t1) {
        return None;
    }
    let (ox, oy, dx, dy) = (a.x - c.x, a.y - c.y, b.x - a.x, b.y - a.y);
    let (qa, qb, qc) = (
        dx * dx + dy * dy,
        2.0 * (ox * dx + oy * dy),
        ox * ox + oy * oy - (r + m).powi(2),
    );
    if qa <= 1e-12 {
        return (qc <= 0.0).then_some(t0);
    }
    let disc = qb * qb - 4.0 * qa * qc;
    if disc < 0.0 {
        return None;
    }
    let (sq, inv2a) = (disc.sqrt(), 0.5 / qa);
    let (enter, exit) = (t0.max((-qb - sq) * inv2a), t1.min((-qb + sq) * inv2a));
    (enter <= exit).then_some(enter)
}

impl TfrVolume {
    /// Return earliest segment parameter `t in [0, 1]` intersecting the inflated volume.
    pub fn intersects_segment(&self, a: Vec3, b: Vec3, margin_m: f64) -> Option<f64> {
        let m = margin_m.max(0.0);
        match *self {
            Self::Cylinder {
                center,
                radius_m,
                min_alt_m,
                max_alt_m,
            } => segment_intersects_cylinder(a, b, center, radius_m, min_alt_m, max_alt_m, m),
            Self::Box3d { min, max } => {
                let (mut t0, mut t1, d) = (0.0_f64, 1.0_f64, b.sub(a));
                let ok = clip_slab(a.x, d.x, min.x - m, max.x + m, &mut t0, &mut t1)
                    && clip_slab(a.y, d.y, min.y - m, max.y + m, &mut t0, &mut t1)
                    && clip_slab(a.z, d.z, min.z - m, max.z + m, &mut t0, &mut t1);
                ok.then_some(t0)
            }
        }
    }
}

/// Time-aware registry managing active NOTAM and TFR volumes.
#[derive(Debug, Default, Clone)]
pub struct NotamRegistry {
    notices: Vec<NotamNotice>,
}

impl NotamRegistry {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn add_notice(&mut self, notice: NotamNotice) -> Result<(), NotamError> {
        if notice.id.trim().is_empty() {
            return Err(NotamError::EmptyId);
        }
        notice.volume.validate()?;
        if self.notices.iter().any(|n| n.id == notice.id) {
            return Err(NotamError::DuplicateNotice(notice.id));
        }
        TimeWindow::new(notice.window.start_epoch_s, notice.window.end_epoch_s)?;
        self.notices.push(notice);
        Ok(())
    }
}

fn validate_query(epoch_s: f64, margin_m: f64) -> Result<(), NotamError> {
    if !epoch_s.is_finite() {
        return Err(NotamError::NonFiniteInput);
    }
    if !margin_m.is_finite() || margin_m < 0.0 {
        return Err(NotamError::InvalidMargin);
    }
    Ok(())
}

impl NotamRegistry {
    pub fn remove_notice(&mut self, id: &str) -> Result<NotamNotice, NotamError> {
        let idx = self
            .notices
            .iter()
            .position(|n| n.id == id)
            .ok_or_else(|| NotamError::NoticeNotFound(id.to_string()))?;
        Ok(self.notices.remove(idx))
    }

    pub fn active_notices(&self, epoch_s: f64) -> Vec<&NotamNotice> {
        self.notices
            .iter()
            .filter(|n| n.window.is_active_at(epoch_s))
            .collect()
    }

    pub fn violated_notices(
        &self,
        point: Vec3,
        epoch_s: f64,
        margin_m: f64,
    ) -> Result<Vec<&NotamNotice>, NotamError> {
        validate_query(epoch_s, margin_m)?;
        if !vec3_finite(point) {
            return Err(NotamError::NonFiniteInput);
        }
        Ok(self
            .active_notices(epoch_s)
            .into_iter()
            .filter(|n| n.volume.contains_point(point, margin_m))
            .collect())
    }
}

impl NotamRegistry {
    pub fn is_airspace_clear(
        &self,
        point: Vec3,
        epoch_s: f64,
        margin_m: f64,
    ) -> Result<bool, NotamError> {
        Ok(self.violated_notices(point, epoch_s, margin_m)?.is_empty())
    }

    pub fn check_segment_conflicts(
        &self,
        start: Vec3,
        end: Vec3,
        epoch_s: f64,
        margin_m: f64,
    ) -> Result<Vec<(&NotamNotice, f64)>, NotamError> {
        validate_query(epoch_s, margin_m)?;
        if !vec3_finite(start) || !vec3_finite(end) {
            return Err(NotamError::NonFiniteInput);
        }
        let mut hits: Vec<(&NotamNotice, f64)> = self
            .active_notices(epoch_s)
            .into_iter()
            .filter_map(|n| {
                n.volume
                    .intersects_segment(start, end, margin_m)
                    .map(|t| (n, t))
            })
            .collect();
        hits.sort_by(|a, b| a.1.total_cmp(&b.1));
        Ok(hits)
    }
}

fn detour_candidates(
    volume: &TfrVolume,
    start: Vec3,
    end: Vec3,
    clearance_m: f64,
) -> (Vec<Vec3>, f64) {
    let (cx, cy, bound_r, max_z) = match *volume {
        TfrVolume::Cylinder {
            center,
            radius_m,
            max_alt_m,
            ..
        } => (center.x, center.y, radius_m, max_alt_m),
        TfrVolume::Box3d { min, max } => {
            let (hx, hy) = (0.5 * (max.x - min.x), 0.5 * (max.y - min.y));
            (
                0.5 * (min.x + max.x),
                0.5 * (min.y + max.y),
                (hx * hx + hy * hy).sqrt(),
                max.z,
            )
        }
    };
    let (dx, dy) = (end.x - start.x, end.y - start.y);
    let len = (dx * dx + dy * dy).sqrt();
    let (nx, ny) = if len > 1e-9 {
        (-dy / len, dx / len)
    } else {
        (1.0, 0.0)
    };
    let mid_z = 0.5 * (start.z + end.z);
    let mut cands = Vec::with_capacity(13);
    for scale in [1.0, 1.5, 2.0, 3.0, 5.0] {
        let offset = (bound_r + clearance_m) * scale;
        for sign in [1.0, -1.0] {
            cands.push(Vec3::new(
                cx + sign * nx * offset,
                cy + sign * ny * offset,
                mid_z,
            ));
        }
    }
    for scale in [1.0, 2.0, 4.0] {
        cands.push(Vec3::new(cx, cy, max_z + clearance_m * scale));
    }
    (cands, max_z + clearance_m)
}

fn seg_len(a: Vec3, b: Vec3) -> f64 {
    ((a.x - b.x).powi(2) + (a.y - b.y).powi(2) + (a.z - b.z).powi(2)).sqrt()
}

impl NotamRegistry {
    /// Generate a deterministic bypass advisory for the earliest conflicting active TFR.
    pub fn advise_reroute(
        &self,
        start: Vec3,
        end: Vec3,
        epoch_s: f64,
        margin_m: f64,
        buffer_m: f64,
    ) -> Result<Option<RerouteAdvisory>, NotamError> {
        if !buffer_m.is_finite() || buffer_m <= 0.0 {
            return Err(NotamError::InvalidMargin);
        }
        let hits = self.check_segment_conflicts(start, end, epoch_s, margin_m)?;
        let Some((notice, entry_t)) = hits.into_iter().next() else {
            return Ok(None);
        };
        let (cands, climb_alt_m) =
            detour_candidates(&notice.volume, start, end, margin_m + buffer_m);
        let mut best: Option<(f64, Vec3)> = None;
        for wp in cands {
            let leg1 = self.check_segment_conflicts(start, wp, epoch_s, margin_m)?;
            let leg2 = self.check_segment_conflicts(wp, end, epoch_s, margin_m)?;
            if leg1.is_empty() && leg2.is_empty() {
                let cost = seg_len(start, wp) + seg_len(wp, end);
                if best.map_or(true, |(b_cost, _)| cost < b_cost) {
                    best = Some((cost, wp));
                }
            }
        }
        let Some((_, waypoint)) = best else {
            return Err(NotamError::NoClearDetour);
        };
        Ok(Some(RerouteAdvisory {
            notice_id: notice.id.clone(),
            severity: notice.severity,
            entry_t,
            waypoint,
            climb_alt_m: Some(climb_alt_m),
        }))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cylinder_notice(id: &str, start_s: f64, end_s: f64) -> NotamNotice {
        NotamNotice {
            id: id.to_string(),
            severity: NotamSeverity::Restricted,
            window: TimeWindow::new(start_s, end_s).expect("valid window"),
            volume: TfrVolume::Cylinder {
                center: Vec3::new(100.0, 0.0, 0.0),
                radius_m: 30.0,
                min_alt_m: 10.0,
                max_alt_m: 90.0,
            },
            reason: "TFR drill".to_string(),
        }
    }

    #[test]
    fn invalid_imported_windows_leave_the_notice_id_available() {
        let mut reg = NotamRegistry::new();
        for (start_epoch_s, end_epoch_s) in [
            (2.0, 1.0),
            (1.0, 1.0),
            (f64::NAN, 2.0),
            (1.0, f64::NAN),
            (f64::NEG_INFINITY, 2.0),
            (1.0, f64::INFINITY),
        ] {
            let mut notice = cylinder_notice("N1", 1.0, 2.0);
            notice.window = TimeWindow {
                start_epoch_s,
                end_epoch_s,
            };
            assert_eq!(reg.add_notice(notice), Err(NotamError::InvalidTimeWindow));
        }
        assert_eq!(reg.add_notice(cylinder_notice("N1", 1.0, 2.0)), Ok(()));
    }

    #[test]
    fn window_filtering_and_registry_validation() {
        assert_eq!(
            TimeWindow::new(200.0, 100.0),
            Err(NotamError::InvalidTimeWindow)
        );
        let mut reg = NotamRegistry::new();
        reg.add_notice(cylinder_notice("N1", 100.0, 200.0))
            .expect("add N1");
        assert_eq!(
            reg.add_notice(cylinder_notice("N1", 100.0, 200.0)),
            Err(NotamError::DuplicateNotice("N1".to_string()))
        );
        assert_eq!(reg.active_notices(99.0).len(), 0);
        assert_eq!(reg.active_notices(150.0).len(), 1);
        assert_eq!(reg.active_notices(201.0).len(), 0);
        assert!(!reg
            .is_airspace_clear(Vec3::new(120.0, 0.0, 50.0), 150.0, 0.0)
            .unwrap());
        assert!(reg
            .is_airspace_clear(Vec3::new(120.0, 0.0, 95.0), 150.0, 0.0)
            .unwrap());
        assert!(!reg
            .is_airspace_clear(Vec3::new(120.0, 0.0, 95.0), 150.0, 10.0)
            .unwrap());
        reg.remove_notice("N1").expect("remove N1");
        assert!(reg
            .is_airspace_clear(Vec3::new(120.0, 0.0, 50.0), 150.0, 0.0)
            .unwrap());
    }

    #[test]
    fn box_violation_segment_intersection_and_reroute_advisory() {
        let mut reg = NotamRegistry::new();
        reg.add_notice(cylinder_notice("CYL", 0.0, 500.0)).unwrap();
        reg.add_notice(NotamNotice {
            id: "BOX".to_string(),
            severity: NotamSeverity::Prohibited,
            window: TimeWindow::new(0.0, 500.0).unwrap(),
            volume: TfrVolume::Box3d {
                min: Vec3::new(200.0, -20.0, 20.0),
                max: Vec3::new(240.0, 20.0, 80.0),
            },
            reason: "Launch box".to_string(),
        })
        .unwrap();
        let hits = reg
            .check_segment_conflicts(
                Vec3::new(0.0, 0.0, 50.0),
                Vec3::new(300.0, 0.0, 50.0),
                100.0,
                0.0,
            )
            .unwrap();
        assert_eq!(hits.len(), 2);
        assert_eq!(hits[0].0.id, "CYL");
        assert_eq!(hits[1].0.id, "BOX");
        assert!((hits[0].1 - 70.0 / 300.0).abs() < 1e-6);
        let adv = reg
            .advise_reroute(
                Vec3::new(0.0, 0.0, 50.0),
                Vec3::new(300.0, 0.0, 50.0),
                100.0,
                5.0,
                10.0,
            )
            .unwrap()
            .expect("reroute advisory");
        assert_eq!(adv.notice_id, "CYL");
        assert!(reg.is_airspace_clear(adv.waypoint, 100.0, 5.0).unwrap());
        assert!(adv.climb_alt_m.unwrap() > 95.0);
        assert!(reg
            .advise_reroute(
                Vec3::new(0.0, 0.0, 50.0),
                Vec3::new(300.0, 0.0, 50.0),
                600.0,
                5.0,
                10.0,
            )
            .unwrap()
            .is_none());
    }

    #[test]
    fn advise_reroute_legs_clear_tfr_or_report_no_clear_detour() {
        let mut reg = NotamRegistry::new();
        reg.add_notice(NotamNotice {
            id: "BIG".to_string(),
            severity: NotamSeverity::Prohibited,
            window: TimeWindow::new(0.0, 500.0).unwrap(),
            volume: TfrVolume::Cylinder {
                center: Vec3::new(0.0, 0.0, 0.0),
                radius_m: 1000.0,
                min_alt_m: 0.0,
                max_alt_m: 500.0,
            },
            reason: "Large TFR".to_string(),
        })
        .unwrap();
        let start = Vec3::new(-2000.0, 0.0, 100.0);
        let end = Vec3::new(2000.0, 0.0, 100.0);
        let adv = reg
            .advise_reroute(start, end, 100.0, 50.0, 100.0)
            .unwrap()
            .expect("clear detour");
        assert!(reg
            .check_segment_conflicts(start, adv.waypoint, 100.0, 50.0)
            .unwrap()
            .is_empty());
        assert!(reg
            .check_segment_conflicts(adv.waypoint, end, 100.0, 50.0)
            .unwrap()
            .is_empty());
        assert!(reg
            .advise_reroute(Vec3::new(0.0, 0.0, 100.0), end, 100.0, 50.0, 100.0)
            .is_err());
    }
}
