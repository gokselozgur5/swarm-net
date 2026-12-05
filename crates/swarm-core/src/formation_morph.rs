//! Dynamic formation morphing and minimum-cost role reassignment.

use crate::formation::{generate_formation, FormationKind};
use crate::vec3::Vec3;

/// Errors returned by formation morph planning and transition steps.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FormationMorphError {
    InvalidConfig,
    InvalidState,
    CorridorTooNarrow,
}

/// Lateral corridor width and spacing limits for adaptive morphing.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CorridorConstraint {
    pub max_width: f64,
    pub min_spacing: f64,
    pub allow_column_morph: bool,
}

/// Configuration for formation slot generation and morph transitions.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MorphConfig {
    pub base_spacing: f64,
    pub transition_speed_mps: f64,
    pub arrival_tolerance_m: f64,
}

impl Default for MorphConfig {
    fn default() -> Self {
        Self { base_spacing: 5.0, transition_speed_mps: 8.0, arrival_tolerance_m: 0.25 }
    }
}

/// Agent identifier and current 3D position.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MorphAgent {
    pub id: u32,
    pub position: Vec3,
}

/// Optimal pairing between an agent and a target formation slot.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RoleAssignment {
    pub agent_id: u32,
    pub slot_index: usize,
    pub target: Vec3,
    pub distance: f64,
}

fn is_finite_vec(v: Vec3) -> bool {
    v.x.is_finite() && v.y.is_finite() && v.z.is_finite()
}

fn validate_config(cfg: &MorphConfig) -> Result<(), FormationMorphError> {
    let ok = cfg.base_spacing.is_finite() && cfg.base_spacing > 0.0
        && cfg.transition_speed_mps.is_finite() && cfg.transition_speed_mps > 0.0
        && cfg.arrival_tolerance_m.is_finite() && cfg.arrival_tolerance_m >= 0.0;
    if ok { Ok(()) } else { Err(FormationMorphError::InvalidConfig) }
}

fn lateral_span(slots: &[Vec3]) -> f64 {
    let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
    for s in slots { lo = lo.min(s.y); hi = hi.max(s.y); }
    if slots.is_empty() { 0.0 } else { hi - lo }
}

/// Generates formation slots adapted to `count` agents and optional lateral `corridor`.
pub fn adapt_formation_slots(
    kind: FormationKind, count: usize, center: Vec3, corridor: Option<CorridorConstraint>, cfg: &MorphConfig,
) -> Result<(FormationKind, f64, Vec<Vec3>), FormationMorphError> {
    validate_config(cfg)?;
    if !is_finite_vec(center) { return Err(FormationMorphError::InvalidState); }
    let (mut eff_kind, mut eff_spacing) = (kind, cfg.base_spacing);
    let mut slots = generate_formation(kind, count, eff_spacing);
    if let Some(c) = corridor {
        if !c.max_width.is_finite() || c.max_width <= 0.0 || !c.min_spacing.is_finite() || c.min_spacing <= 0.0 {
            return Err(FormationMorphError::InvalidConfig);
        }
        let span = lateral_span(&slots);
        if span > c.max_width && span > 1e-9 {
            let scaled = cfg.base_spacing * (c.max_width / span);
            if scaled >= c.min_spacing {
                eff_spacing = scaled;
            } else if c.allow_column_morph {
                eff_kind = FormationKind::Line;
                eff_spacing = c.min_spacing;
            } else {
                return Err(FormationMorphError::CorridorTooNarrow);
            }
            slots = generate_formation(eff_kind, count, eff_spacing);
        }
    }
    Ok((eff_kind, eff_spacing, slots.into_iter().map(|s| s.add(center)).collect()))
}
