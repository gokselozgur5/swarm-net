//! 3D airspace corridor and deconfliction primitives for swarm operations.

use crate::vec3::Vec3;

#[derive(Debug, Clone, PartialEq)]
pub enum AirspaceError {
    InvalidAltitudeBand,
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
        Ok(Self { min_alt_m, max_alt_m })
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
        self.conflicting_corridors(point).is_empty()
    }

    pub fn conflicting_corridors(&self, point: Vec3) -> Vec<&str> {
        self.corridors
            .iter()
            .filter(|c| c.band.contains(point.z) && point_to_segment_dist_2d(point, c.start, c.end) <= c.radius_m)
            .map(|c| c.id.as_str())
            .collect()
    }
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
