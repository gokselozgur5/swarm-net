//! CLI and benchmark binary for swarm-core.

use std::env;
use std::time::Instant;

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

/// Run a short 20-drone demonstration and print the final centroid.
pub fn run_demo() {
    let mut agents = build_agents(DRONE_COUNT);
    for _ in 0..10 {
        run_swarm_step(&mut agents, TIME_STEP);
    }
    let sum = agents
        .iter()
        .fold(Vec3::default(), |acc, a| acc.add(a.pos));
    let centroid = sum.scale(1.0 / agents.len() as f64);
    println!(
        "demo complete: drones={} centroid=({:.2}, {:.2}, {:.2})",
        agents.len(),
        centroid.x,
        centroid.y,
        centroid.z
    );
}

/// Benchmark 20-drone simulation steps and return average microseconds per step.
pub fn run_bench(steps: usize) -> f64 {
    let mut agents = build_agents(DRONE_COUNT);
    let start = Instant::now();
    for _ in 0..steps {
        run_swarm_step(&mut agents, TIME_STEP);
    }
    let elapsed_us = start.elapsed().as_secs_f64() * 1_000_000.0;
    let avg_us = if steps > 0 { elapsed_us / steps as f64 } else { 0.0 };
    println!(
        "bench complete: drones={} steps={} total_us={:.2} avg_step_us={:.2}",
        agents.len(),
        steps,
        elapsed_us,
        avg_us
    );
    avg_us
}

fn main() {
    match parse_args(env::args()) {
        Ok(CliCommand::Demo) => run_demo(),
        Ok(CliCommand::Bench { steps }) => {
            run_bench(steps);
        }
        Err(err) => {
            eprintln!("{err}");
            std::process::exit(1);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::{build_agents, parse_args, run_bench, run_swarm_step, CliCommand, DRONE_COUNT};

    #[test]
    fn parse_args_supports_demo_and_bench() {
        let demo = parse_args(["swarm_cli".to_string(), "demo".to_string()]).unwrap();
        assert_eq!(demo, CliCommand::Demo);

        let bench = parse_args([
            "swarm_cli".to_string(),
            "bench".to_string(),
            "25".to_string(),
        ])
        .unwrap();
        assert_eq!(bench, CliCommand::Bench { steps: 25 });
        assert!(parse_args(["swarm_cli".to_string(), "bad".to_string()]).is_err());
    }

    #[test]
    fn bench_runs_20_drones_with_positive_timing() {
        let mut agents = build_agents(DRONE_COUNT);
        assert_eq!(agents.len(), 20);
        let initial_x = agents[0].pos.x;
        run_swarm_step(&mut agents, 0.1);
        assert!(agents[0].pos.x > initial_x);
        assert!(run_bench(5) > 0.0);
    }
}
