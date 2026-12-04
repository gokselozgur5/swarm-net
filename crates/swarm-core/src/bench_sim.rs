//! 100-drone swarm step benchmark and stress harness.

use crate::jamming::JammingFilter;
use crate::orca::AgentState;
use crate::sim::{SimAgent, SimConfig, SimTask, SwarmSimulator};
use crate::vec3::Vec3;
use std::time::Instant;

/// Configuration for a swarm step benchmark and stress run.
#[derive(Debug, Clone)]
pub struct BenchConfig {
    pub drone_count: usize,
    pub steps: usize,
    pub spacing_m: f64,
    pub sim: SimConfig,
}

impl Default for BenchConfig {
    fn default() -> Self {
        Self {
            drone_count: 100,
            steps: 50,
            spacing_m: 12.0,
            sim: SimConfig::default(),
        }
    }
}

/// Summary metrics produced by `run_swarm_benchmark`.
#[derive(Debug, Clone, PartialEq)]
pub struct BenchReport {
    pub drone_count: usize,
    pub steps_executed: usize,
    pub total_assignments: usize,
    pub total_dropped_packets: usize,
    pub total_elapsed_ms: f64,
    pub avg_step_us: f64,
    pub max_step_us: f64,
}
