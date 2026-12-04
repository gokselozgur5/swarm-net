//! CLI and benchmark binary for swarm-core.

use std::env;

use swarm_core::{generate_formation, orca_step, AgentState, FormationKind, Vec3};

const DRONE_COUNT: usize = 20;
const TIME_STEP: f64 = 0.1;

/// Supported CLI subcommands.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum CliCommand {
    Demo,
    Bench { steps: usize },
}

/// Parse command-line arguments into a `CliCommand`.
pub fn parse_args<I>(args: I) -> Result<CliCommand, String>
where
    I: IntoIterator<Item = String>,
{
    let mut iter = args.into_iter().skip(1);
    match iter.next().as_deref() {
        Some("demo") | None => Ok(CliCommand::Demo),
        Some("bench") => {
            let steps = match iter.next() {
                Some(raw) => raw.parse::<usize>().map_err(|e| format!("invalid steps: {e}"))?,
                None => 100,
            };
            Ok(CliCommand::Bench { steps })
        }
        Some(other) => Err(format!("unknown subcommand: {other}")),
    }
}

/// Build initial kinematic states for `count` drones in a grid formation.
pub fn build_agents(count: usize) -> Vec<AgentState> {
    generate_formation(FormationKind::Grid, count, 10.0)
        .into_iter()
        .map(|pos| AgentState {
            pos,
            vel: Vec3::default(),
            pref_vel: Vec3::new(1.0, 0.0, 0.0),
            radius: 1.5,
            max_speed: 5.0,
        })
        .collect()
}

/// Advance all agents by one ORCA simulation step.
pub fn run_swarm_step(agents: &mut [AgentState], dt: f64) {
    let snapshot = agents.to_vec();
    for (idx, agent) in agents.iter_mut().enumerate() {
        let next_vel = orca_step(agent, &snapshot, 2.0);
        agent.vel = next_vel;
        agent.pos = agent.pos.add(next_vel.scale(dt));
        let _ = idx;
    }
}

fn main() {
    if let Err(err) = parse_args(env::args()) {
        eprintln!("{err}");
        std::process::exit(1);
    }
}
