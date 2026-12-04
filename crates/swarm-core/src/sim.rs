//! Multi-step swarm simulation runner combining auction, ORCA, jamming, and avoidance.

use crate::auction::{assign_tasks, Bid, TaskAssignment};
use crate::avoidance::{separation_vector, AvoidanceConfig};
use crate::jamming::JammingFilter;
use crate::orca::{orca_step, AgentState};
use crate::vec3::Vec3;

/// Configuration for a multi-step swarm simulation run.
#[derive(Debug, Clone)]
pub struct SimConfig {
    pub dt: f64,
    pub orca_horizon: f64,
    pub avoidance: AvoidanceConfig,
}

impl Default for SimConfig {
    fn default() -> Self {
        Self {
            dt: 0.1,
            orca_horizon: 1.5,
            avoidance: AvoidanceConfig::default(),
        }
    }
}

/// Simulated agent combining an identifier with ORCA kinematic state.
#[derive(Debug, Clone, Copy)]
pub struct SimAgent {
    pub id: u32,
    pub state: AgentState,
}

/// Target task position in 3D space.
#[derive(Debug, Clone, Copy)]
pub struct SimTask {
    pub id: u32,
    pub pos: Vec3,
}

/// Per-step telemetry summary produced by `SwarmSimulator::step`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SimStepMetrics {
    pub step_index: usize,
    pub assignments: usize,
    pub dropped_packets: usize,
}
