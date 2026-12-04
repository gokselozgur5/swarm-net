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

fn build_grid_swarm(drone_count: usize, spacing_m: f64) -> (Vec<SimAgent>, Vec<SimTask>) {
    let cols = (drone_count as f64).sqrt().ceil().max(1.0) as usize;
    let mut agents = Vec::with_capacity(drone_count);
    let mut tasks = Vec::with_capacity(drone_count);
    for i in 0..drone_count {
        let row = (i / cols) as f64;
        let col = (i % cols) as f64;
        let pos = Vec3::new(col * spacing_m, row * spacing_m, 30.0);
        let target = Vec3::new(pos.x + spacing_m * 2.0, pos.y + spacing_m, 30.0);
        agents.push(SimAgent {
            id: i as u32,
            state: AgentState { position: pos, velocity: Vec3::zero(), pref_velocity: Vec3::new(2.0, 1.0, 0.0), radius: 1.0, max_speed: 12.0 },
        });
        tasks.push(SimTask { id: i as u32, pos: target });
    }
    (agents, tasks)
}

/// Run a multi-step swarm benchmark and return step timing and throughput metrics.
pub fn run_swarm_benchmark(config: &BenchConfig) -> BenchReport {
    let (agents, tasks) = build_grid_swarm(config.drone_count, config.spacing_m);
    let mut sim = SwarmSimulator::new(agents, tasks, JammingFilter::default(), config.sim.clone());
    let mut total_assignments = 0usize;
    let mut total_dropped_packets = 0usize;
    let mut max_step_us = 0.0f64;
    let total_start = Instant::now();
    for _ in 0..config.steps {
        let step_start = Instant::now();
        let metrics = sim.step();
        let step_us = step_start.elapsed().as_secs_f64() * 1_000_000.0;
        if step_us > max_step_us {
            max_step_us = step_us;
        }
        total_assignments += metrics.assignments;
        total_dropped_packets += metrics.dropped_packets;
    }
    let total_elapsed_ms = total_start.elapsed().as_secs_f64() * 1000.0;
    let avg_step_us = if config.steps > 0 { (total_elapsed_ms * 1000.0) / config.steps as f64 } else { 0.0 };
    BenchReport {
        drone_count: config.drone_count,
        steps_executed: config.steps,
        total_assignments,
        total_dropped_packets,
        total_elapsed_ms,
        avg_step_us,
        max_step_us,
    }
}
