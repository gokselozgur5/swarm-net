//! Dynamic formation morphing and minimum-cost role reassignment.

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
