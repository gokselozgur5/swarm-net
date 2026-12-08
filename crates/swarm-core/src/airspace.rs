//! 3D airspace corridor and deconfliction primitives for swarm operations.

use crate::vec3::Vec3;

#[derive(Debug, Clone, PartialEq)]
pub enum AirspaceError {
    InvalidAltitudeBand,
    InvalidCorridorGeometry,
    DuplicateCorridor(String),
    CorridorNotFound(String),
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AltitudeBand {
    pub min_alt_m: f64,
    pub max_alt_m: f64,
}

impl AltitudeBand {
    pub fn new(min_alt_m: f64, max_alt_m: f64) -> Result<Self, AirspaceError> {
        if !min_alt_m.is_finite() || !max_alt_m.is_finite() || min_alt_m >= max_alt_m {
            return Err(AirspaceError::InvalidAltitudeBand);
        }
        Ok(Self {
            min_alt_m,
            max_alt_m,
        })
    }

    pub fn contains(&self, alt_m: f64) -> bool {
        alt_m >= self.min_alt_m && alt_m <= self.max_alt_m
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct AirspaceCorridor {
    pub id: String,
    pub start: Vec3,
    pub end: Vec3,
    pub radius_m: f64,
    pub band: AltitudeBand,
}

#[derive(Debug, Default, Clone)]
pub struct AirspaceManager {
    corridors: Vec<AirspaceCorridor>,
}

impl AirspaceManager {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn add_corridor(&mut self, corridor: AirspaceCorridor) -> Result<(), AirspaceError> {
        if self.corridors.iter().any(|c| c.id == corridor.id) {
            return Err(AirspaceError::DuplicateCorridor(corridor.id));
        }
        if !finite_point(corridor.start)
            || !finite_point(corridor.end)
            || !corridor.radius_m.is_finite()
            || corridor.radius_m <= 0.0
        {
            return Err(AirspaceError::InvalidCorridorGeometry);
        }
        AltitudeBand::new(corridor.band.min_alt_m, corridor.band.max_alt_m)?;
        self.corridors.push(corridor);
        Ok(())
    }

    pub fn remove_corridor(&mut self, id: &str) -> Result<AirspaceCorridor, AirspaceError> {
        let idx = self
            .corridors
            .iter()
            .position(|c| c.id == id)
            .ok_or_else(|| AirspaceError::CorridorNotFound(id.to_string()))?;
        Ok(self.corridors.remove(idx))
    }

    pub fn is_clear(&self, point: Vec3) -> bool {
        finite_point(point) && self.conflicting_corridors(point).is_empty()
    }

    pub fn conflicting_corridors(&self, point: Vec3) -> Vec<&str> {
        // Every registered corridor remains a possible conflict for an unknown position.
        let unknown = !finite_point(point);
        self.corridors
            .iter()
            .filter(|c| {
                unknown
                    || c.band.contains(point.z)
                        && point_to_segment_dist_2d(point, c.start, c.end) <= c.radius_m
            })
            .map(|c| c.id.as_str())
            .collect()
    }
}

fn finite_point(point: Vec3) -> bool {
    point.x.is_finite() && point.y.is_finite() && point.z.is_finite()
}

fn point_to_segment_dist_2d(p: Vec3, a: Vec3, b: Vec3) -> f64 {
    let abx = b.x - a.x;
    let aby = b.y - a.y;
    let len_sq = abx * abx + aby * aby;
    if len_sq <= 1e-12 {
        return ((p.x - a.x).powi(2) + (p.y - a.y).powi(2)).sqrt();
    }
    let t = (((p.x - a.x) * abx + (p.y - a.y) * aby) / len_sq).clamp(0.0, 1.0);
    let proj_x = a.x + t * abx;
    let proj_y = a.y + t * aby;
    ((p.x - proj_x).powi(2) + (p.y - proj_y).powi(2)).sqrt()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample_corridor(id: &str) -> AirspaceCorridor {
        AirspaceCorridor {
            id: id.to_string(),
            start: Vec3::new(0.0, 0.0, 50.0),
            end: Vec3::new(100.0, 0.0, 50.0),
            radius_m: 15.0,
            band: AltitudeBand::new(40.0, 80.0).expect("valid band"),
        }
    }

    #[test]
    fn altitude_band_validation_and_bounds() {
        assert_eq!(
            AltitudeBand::new(80.0, 40.0),
            Err(AirspaceError::InvalidAltitudeBand)
        );
        let band = AltitudeBand::new(20.0, 60.0).expect("valid band");
        assert!(band.contains(20.0));
        assert!(band.contains(60.0));
        assert!(!band.contains(61.0));
    }

    #[test]
    fn unknown_position_cannot_be_cleared() {
        let mut registry = AirspaceManager::new();
        let point = Vec3::new(0.0, f64::NAN, 0.0);
        assert!(!registry.is_clear(point));
        registry.add_corridor(sample_corridor("first")).unwrap();
        assert!(!registry.is_clear(point));
        assert_eq!(registry.conflicting_corridors(point), vec!["first"]);
    }

    #[test]
    fn invalid_geometry_does_not_reserve_the_identifier() {
        let mut registry = AirspaceManager::new();
        let valid = sample_corridor("first");
        let mut band = valid.band;
        band.max_alt_m = band.min_alt_m;
        for invalid in [
            AirspaceCorridor {
                radius_m: 0.0,
                ..valid.clone()
            },
            AirspaceCorridor {
                radius_m: f64::NAN,
                ..valid.clone()
            },
            AirspaceCorridor {
                start: Vec3::new(0.0, 0.0, f64::INFINITY),
                ..valid.clone()
            },
            AirspaceCorridor {
                end: Vec3::new(f64::NAN, 0.0, 0.0),
                ..valid.clone()
            },
            AirspaceCorridor {
                band,
                ..valid.clone()
            },
        ] {
            assert!(registry.add_corridor(invalid).is_err());
        }
        assert_eq!(registry.add_corridor(valid), Ok(()));
    }

    #[test]
    fn corridor_conflict_and_removal() {
        let mut mgr = AirspaceManager::new();
        mgr.add_corridor(sample_corridor("c1")).expect("add c1");
        assert_eq!(
            mgr.add_corridor(sample_corridor("c1")),
            Err(AirspaceError::DuplicateCorridor("c1".to_string()))
        );
        assert!(!mgr.is_clear(Vec3::new(50.0, 10.0, 55.0)));
        assert!(mgr.is_clear(Vec3::new(50.0, 10.0, 90.0)));
        assert!(mgr.is_clear(Vec3::new(50.0, 30.0, 55.0)));
        mgr.remove_corridor("c1").expect("remove c1");
        assert!(mgr.is_clear(Vec3::new(50.0, 10.0, 55.0)));
    }
}
