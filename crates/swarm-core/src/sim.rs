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

/// Stateful multi-step swarm simulator.
#[derive(Debug, Clone)]
pub struct SwarmSimulator {
    pub config: SimConfig,
    pub agents: Vec<SimAgent>,
    pub tasks: Vec<SimTask>,
    pub jamming: JammingFilter,
    pub step_count: usize,
}

impl SwarmSimulator {
    /// Create a new simulator with initial agents, tasks, jamming filter, and config.
    pub fn new(
        agents: Vec<SimAgent>,
        tasks: Vec<SimTask>,
        jamming: JammingFilter,
        config: SimConfig,
    ) -> Self {
        Self {
            config,
            agents,
            tasks,
            jamming,
            step_count: 0,
        }
    }

    /// Build inverse-distance bids and solve 1-to-1 task assignments.
    pub fn assign_current_tasks(&self) -> Vec<TaskAssignment> {
        let mut bids = Vec::with_capacity(self.agents.len() * self.tasks.len());
        for a in &self.agents {
            for t in &self.tasks {
                let dist = t.pos.sub(a.state.pos).norm();
                bids.push(Bid {
                    agent_id: a.id,
                    task_id: t.id,
                    score: 1.0 / (1.0 + dist),
                });
            }
        }
        assign_tasks(&bids)
    }

    /// Advance the simulation by one `dt` step.
    pub fn step(&mut self) -> SimStepMetrics {
        let assignments = self.assign_current_tasks();
        let mut dropped_packets = 0usize;
        let snapshot: Vec<AgentState> = self.agents.iter().map(|a| a.state).collect();
        let positions: Vec<Vec3> = snapshot.iter().map(|s| s.pos).collect();
        let mut next_states = snapshot.clone();
        let neighbor_cap = snapshot.len().saturating_sub(1);
        let mut neighbors = Vec::with_capacity(neighbor_cap);
        let mut neighbor_pos = Vec::with_capacity(neighbor_cap);

        for (i, agent) in self.agents.iter().enumerate() {
            neighbors.clear();
            neighbor_pos.clear();
            for (j, state) in snapshot.iter().enumerate() {
                if j != i {
                    neighbors.push(*state);
                    neighbor_pos.push(positions[j]);
                }
            }

            let mut goal = None;
            if let Some(a) = assignments.iter().find(|a| a.agent_id == agent.id) {
                let drop_pkt = self.jamming.should_drop(
                    agent.state.pos,
                    agent.id as u64,
                    a.task_id as u64,
                    self.step_count as u64,
                );
                if drop_pkt.unwrap() {
                    dropped_packets += 1;
                } else if let Some(task) = self.tasks.iter().find(|t| t.id == a.task_id) {
                    goal = Some(task.pos);
                    let dir = task.pos.sub(agent.state.pos);
                    let dist = dir.norm();
                    next_states[i].pref_vel = if dist > 1e-6 {
                        dir.scale(agent.state.max_speed / dist)
                    } else {
                        Vec3::default()
                    };
                } else {
                    next_states[i].pref_vel = Vec3::default();
                }
            } else {
                next_states[i].pref_vel = Vec3::default();
            }
            let orca_v = orca_step(&next_states[i], &neighbors, self.config.orca_horizon);
            let rep = separation_vector(next_states[i].pos, &neighbor_pos, self.config.avoidance);
            let vel = orca_v.add(rep).clamp_norm(agent.state.max_speed);
            let dt = if self.config.dt.is_finite() && self.config.dt > 0.0 {
                self.config.dt
            } else {
                0.0
            };
            next_states[i].vel = vel;
            let mut disp = vel.scale(dt);
            if let Some(goal) = goal {
                let to_goal = goal.sub(next_states[i].pos);
                let dist = to_goal.norm();
                let step_len = disp.norm();
                let aligned = dist > 0.0
                    && step_len > dist
                    && disp.dot(to_goal) >= step_len * dist * (1.0 - 1e-9);
                if aligned {
                    disp = to_goal;
                }
            }
            next_states[i].pos = next_states[i].pos.add(disp);
        }
        for (agent, st) in self.agents.iter_mut().zip(next_states) {
            agent.state = st;
        }
        self.step_count += 1;
        SimStepMetrics {
            step_index: self.step_count,
            assignments: assignments.len(),
            dropped_packets,
        }
    }

    /// Run `steps` simulation iterations and collect per-step metrics.
    pub fn run(&mut self, steps: usize) -> Vec<SimStepMetrics> {
        (0..steps).map(|_| self.step()).collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::jamming::JamZone;

    fn mk_agent(id: u32, pos: Vec3) -> SimAgent {
        SimAgent {
            id,
            state: AgentState {
                pos,
                vel: Vec3::default(),
                pref_vel: Vec3::default(),
                radius: 0.5,
                max_speed: 2.0,
            },
        }
    }

    #[test]
    fn agents_advance_toward_assigned_tasks() {
        let agents = vec![
            mk_agent(1, Vec3::new(0.0, 0.0, 0.0)),
            mk_agent(2, Vec3::new(0.0, 20.0, 0.0)),
        ];
        let tasks = vec![
            SimTask {
                id: 10,
                pos: Vec3::new(10.0, 0.0, 0.0),
            },
            SimTask {
                id: 20,
                pos: Vec3::new(10.0, 20.0, 0.0),
            },
        ];
        let mut sim = SwarmSimulator::new(
            agents,
            tasks,
            JammingFilter::default(),
            SimConfig::default(),
        );
        let metrics = sim.run(5);
        assert_eq!(metrics.len(), 5);
        assert_eq!(metrics[0].assignments, 2);
        assert!(sim.agents[0].state.pos.x > 0.5);
        assert!(sim.agents[1].state.pos.x > 0.5);
    }

    #[test]
    fn jamming_zone_drops_packets_inside_radius() {
        let agents = vec![mk_agent(1, Vec3::new(0.0, 0.0, 0.0))];
        let tasks = vec![SimTask {
            id: 10,
            pos: Vec3::new(10.0, 0.0, 0.0),
        }];
        let zone = JamZone::new(Vec3::new(0.0, 0.0, 0.0), 5.0, 1.0).unwrap();
        let mut sim = SwarmSimulator::new(
            agents,
            tasks,
            JammingFilter::new(vec![zone], 7),
            SimConfig::default(),
        );
        let m = sim.step();
        assert_eq!(m.dropped_packets, 1);
        assert_eq!(sim.agents[0].state.pos.x, 0.0);
    }

    #[test]
    fn unassigned_agent_decelerates_to_zero() {
        let mut agent = mk_agent(1, Vec3::new(1.0, 2.0, 0.0));
        agent.state.vel = Vec3::new(2.0, 0.0, 0.0);
        agent.state.pref_vel = Vec3::new(2.0, 0.0, 0.0);
        let mut sim = SwarmSimulator::new(
            vec![agent],
            Vec::new(),
            JammingFilter::default(),
            SimConfig::default(),
        );
        sim.step();
        assert!(sim.agents[0].state.pref_vel.norm() < 1e-9);
        assert!(sim.agents[0].state.vel.norm() < 1e-9);
        let stopped = sim.agents[0].state.pos;
        sim.step();
        assert_eq!(sim.agents[0].state.pos, stopped);
    }

    #[test]
    fn non_finite_or_negative_dt_does_not_corrupt_positions() {
        for bad_dt in [f64::NAN, f64::INFINITY, -1.0] {
            let agents = vec![mk_agent(1, Vec3::new(0.0, 0.0, 0.0))];
            let tasks = vec![SimTask {
                id: 10,
                pos: Vec3::new(10.0, 0.0, 0.0),
            }];
            let cfg = SimConfig {
                dt: bad_dt,
                ..SimConfig::default()
            };
            let mut sim = SwarmSimulator::new(agents, tasks, JammingFilter::default(), cfg);
            sim.step();
            let pos = sim.agents[0].state.pos;
            assert!(pos.x.is_finite() && pos.x == 0.0);
        }
    }
}
