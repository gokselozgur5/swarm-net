//! CLI and benchmark binary for swarm-core.

use std::env;
use std::time::Instant;

use swarm_core::{
    batch_handoff, generate_formation, orca_step, AgentState, CotEvent, CotPoint, Detection,
    DroneCandidate, FormationKind, JamZone, Vec3,
};

const DRONE_COUNT: usize = 20;
const DEMO_DRONE_COUNT: usize = 8;
const TIME_STEP: f64 = 0.1;

/// State of a single drone in the 8-drone demo mission.
#[derive(Debug, Clone)]
pub struct DemoDrone {
    pub id: String,
    pub state: AgentState,
    pub jammed: bool,
    pub task: String,
}

/// Summary metrics produced by `run_demo_mission`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DemoReport {
    pub active_drones: usize,
    pub jammed_drones: usize,
    pub locked_drones: Vec<String>,
    pub cot_xml: String,
}

/// Supported CLI subcommands.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum CliCommand {
    Demo,
    Bench { steps: usize },
    Help,
}

fn is_help(token: &str) -> bool {
    token == "--help" || token == "-h"
}

fn finish<I>(command: CliCommand, mut rest: I) -> Result<CliCommand, String>
where
    I: Iterator<Item = String>,
{
    let help_allowed = !matches!(command, CliCommand::Bench { .. });
    match rest.next() {
        Some(token) if help_allowed && is_help(&token) => match rest.next() {
            Some(extra) => Err(format!("unexpected argument: {extra}")),
            None => Ok(CliCommand::Help),
        },
        Some(token) => Err(format!("unexpected argument: {token}")),
        None => Ok(command),
    }
}

/// Parse command-line arguments into a `CliCommand`.
pub fn parse_args<I>(args: I) -> Result<CliCommand, String>
where
    I: IntoIterator<Item = String>,
{
    let mut iter = args.into_iter().skip(1);
    match iter.next().as_deref() {
        Some(token) if is_help(token) => finish(CliCommand::Help, iter),
        Some("demo") | None => finish(CliCommand::Demo, iter),
        Some("bench") => match iter.next() {
            Some(raw) if is_help(&raw) => finish(CliCommand::Help, iter),
            Some(raw) => {
                let steps = raw
                    .parse::<usize>()
                    .map_err(|e| format!("invalid steps: {e}"))?;
                finish(CliCommand::Bench { steps }, iter)
            }
            None => Ok(CliCommand::Bench { steps: 100 }),
        },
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
    let mut neighbors = Vec::with_capacity(snapshot.len().saturating_sub(1));
    for idx in 0..agents.len() {
        neighbors.clear();
        for (j, state) in snapshot.iter().enumerate() {
            if j != idx {
                neighbors.push(*state);
            }
        }
        let next_vel = orca_step(&agents[idx], &neighbors, 2.0);
        agents[idx].vel = next_vel;
        agents[idx].pos = agents[idx].pos.add(next_vel.scale(dt));
    }
}

/// Build initial 8-drone Area Search formation for the demo mission.
pub fn init_demo_drones() -> Vec<DemoDrone> {
    generate_formation(FormationKind::Grid, DEMO_DRONE_COUNT, 10.0)
        .into_iter()
        .enumerate()
        .map(|(i, pos)| DemoDrone {
            id: format!("drone-{}", i + 1),
            state: AgentState {
                pos,
                vel: Vec3::default(),
                pref_vel: Vec3::new(1.5, 0.4, 0.0),
                radius: 1.5,
                max_speed: 5.0,
            },
            jammed: false,
            task: format!("area-search-{}", i + 1),
        })
        .collect()
}

/// Advance active demo drones by one ORCA step.
pub fn step_demo_drones(drones: &mut [DemoDrone], dt: f64) {
    let active: Vec<(usize, AgentState)> = drones
        .iter()
        .enumerate()
        .filter(|(_, d)| !d.jammed)
        .map(|(i, d)| (i, d.state))
        .collect();
    let mut neighbors = Vec::with_capacity(active.len().saturating_sub(1));
    for (idx, state) in &active {
        neighbors.clear();
        for (j, neighbor) in &active {
            if j != idx {
                neighbors.push(*neighbor);
            }
        }
        let next_vel = orca_step(state, &neighbors, 2.0);
        drones[*idx].state.vel = next_vel;
        drones[*idx].state.pos = drones[*idx].state.pos.add(next_vel.scale(dt));
    }
}

/// Mark up to 2 drones entering the jamming zone as failed over and re-allocate tasks.
pub fn apply_jamming_failover(drones: &mut [DemoDrone], zone: &JamZone) -> usize {
    let mut jammed_count = 0;
    for drone in drones.iter_mut() {
        if jammed_count < 2 && zone.contains(drone.state.pos).unwrap() {
            drone.jammed = true;
            drone.task = "jammed-failover".to_string();
            jammed_count += 1;
        }
    }
    let mut slot = 1;
    for drone in drones.iter_mut().filter(|d| !d.jammed) {
        drone.task = format!("realloc-search-{slot}");
        slot += 1;
    }
    jammed_count
}

fn drone_numeric_id(id: &str) -> u32 {
    id.rsplit_once('-')
        .and_then(|(_, raw)| raw.parse().ok())
        .unwrap_or(0)
}

/// Simulate Drone-1 detecting a vehicle target and handing off lock to nearest 2 drones.
pub fn apply_vision_handoff(drones: &mut [DemoDrone], target_pos: Vec3) -> Vec<String> {
    let detections = vec![
        Detection {
            id: 1,
            label: "vehicle".to_string(),
            confidence: 0.94,
            position: target_pos,
        },
        Detection {
            id: 2,
            label: "vehicle".to_string(),
            confidence: 0.89,
            position: target_pos,
        },
    ];
    let candidates: Vec<DroneCandidate> = drones
        .iter()
        .filter(|d| !d.jammed && d.id != "drone-1")
        .map(|d| DroneCandidate {
            drone_id: drone_numeric_id(&d.id),
            position: d.state.pos,
            available: true,
        })
        .collect();
    let tasks = batch_handoff(&detections, &candidates, 0.7);
    let locked: Vec<String> = tasks
        .into_iter()
        .map(|t| format!("drone-{}", t.drone_id))
        .collect();
    for drone in drones.iter_mut() {
        if locked.contains(&drone.id) {
            drone.task = "target-lock-vehicle".to_string();
        }
    }
    locked
}

/// Render a compact 24x8 ASCII radar frame showing active (A), jammed (X), and locked (L) drones.
pub fn render_radar_frame(drones: &[DemoDrone], step: usize) -> String {
    let mut grid = [['.'; 24]; 8];
    for drone in drones {
        let col = ((drone.state.pos.x + 20.0) / 4.0).clamp(0.0, 23.0) as usize;
        let row = ((drone.state.pos.y + 10.0) / 4.0).clamp(0.0, 7.0) as usize;
        grid[row][col] = if drone.jammed {
            'X'
        } else if drone.task.starts_with("target-lock") {
            'L'
        } else {
            'A'
        };
    }
    let body: String = grid
        .iter()
        .map(|r| r.iter().collect::<String>())
        .collect::<Vec<_>>()
        .join("\n");
    format!("[radar step={step:02}]\n{body}")
}

fn local_to_cot_point(pos: Vec3) -> CotPoint {
    const EARTH_RADIUS_M: f64 = 6_378_137.0;
    let lat_rad = 41.0082_f64.to_radians();
    let d_lat = (pos.y / EARTH_RADIUS_M).to_degrees();
    let cos_lat = lat_rad.cos();
    let d_lon = if cos_lat.abs() < 1e-12 {
        0.0
    } else {
        (pos.x / (EARTH_RADIUS_M * cos_lat)).to_degrees()
    };
    CotPoint {
        lat: 41.0082 + d_lat,
        lon: 28.9784 + d_lon,
        hae: 120.0 + pos.z,
    }
}

fn cot_timestamp(offset_ms: u64) -> String {
    let total_s = offset_ms / 1000;
    let (frac, second, minute) = (offset_ms % 1000, total_s % 60, (total_s / 60) % 60);
    format!(
        "2026-12-04T{:02}:{:02}:{:02}.{:03}Z",
        9 + total_s / 3600,
        minute,
        second,
        frac
    )
}

/// Run the full 8-drone demo mission and return structured telemetry.
pub fn run_demo_mission() -> DemoReport {
    let mut drones = init_demo_drones();
    let jam_zone = JamZone::new(Vec3::new(10.0, 5.0, 0.0), 12.0, 1.0).unwrap();
    let target_pos = Vec3::new(22.0, 4.0, 0.0);
    let mut locked_drones = Vec::new();

    for step in 0..=20 {
        step_demo_drones(&mut drones, TIME_STEP);
        if step == 9 || step == 10 || step == 20 {
            if step == 10 {
                let jammed = apply_jamming_failover(&mut drones, &jam_zone);
                println!("step=10 event=jamming_failover jammed={jammed} realloc=active");
            }
            if step == 20 {
                locked_drones = apply_vision_handoff(&mut drones, target_pos);
                println!("step=20 event=vision_handoff target=vehicle locked={locked_drones:?}");
            }
            println!("{}", render_radar_frame(&drones, step));
        }
    }

    let leader = drones.iter().find(|d| d.id == "drone-1").expect("drone-1");
    let elapsed_ms = ((TIME_STEP * 1000.0).round() as u64).saturating_mul(21);
    let time = cot_timestamp(elapsed_ms);
    let stale = cot_timestamp(elapsed_ms + 5 * 60 * 1000);
    let cot_xml = CotEvent::drone(
        "drone-1",
        "SWARM-1",
        local_to_cot_point(leader.state.pos),
        &time,
        &stale,
    )
    .to_xml();
    let jammed_drones = drones.iter().filter(|d| d.jammed).count();
    let active_drones = drones.len() - jammed_drones;
    DemoReport {
        active_drones,
        jammed_drones,
        locked_drones,
        cot_xml,
    }
}

/// Run the 8-drone demonstration and print CoT XML and final telemetry summary.
pub fn run_demo() {
    let report = run_demo_mission();
    println!("cot_sample={}", report.cot_xml);
    println!(
        "demo complete: active={} jammed={} locked={:?}",
        report.active_drones, report.jammed_drones, report.locked_drones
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
    let avg_us = if steps > 0 {
        elapsed_us / steps as f64
    } else {
        0.0
    };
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
        Ok(CliCommand::Help) => {
            println!("usage: swarm_cli [demo | bench [steps]]");
            println!("       swarm_cli [--help | -h]");
            println!("       swarm_cli demo [--help | -h]");
            println!("       swarm_cli bench [--help | -h]");
        }
        Err(err) => {
            eprintln!("{err}");
            std::process::exit(1);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::{
        apply_jamming_failover, apply_vision_handoff, build_agents, init_demo_drones, parse_args,
        run_bench, run_demo_mission, run_swarm_step, step_demo_drones, CliCommand, JamZone, Vec3,
        DRONE_COUNT,
    };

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
    fn parse_args_help_and_rejects_trailing() {
        let top = parse_args(["swarm_cli".into(), "--help".into()]).unwrap();
        assert_eq!(top, CliCommand::Help);
        let demo_help = parse_args(["swarm_cli".into(), "demo".into(), "--help".into()]).unwrap();
        assert_eq!(demo_help, CliCommand::Help);
        let bench_help = parse_args(["swarm_cli".into(), "bench".into(), "-h".into()]).unwrap();
        assert_eq!(bench_help, CliCommand::Help);
        assert!(parse_args(["swarm_cli".into(), "demo".into(), "extra".into()]).is_err());
        assert!(parse_args([
            "swarm_cli".into(),
            "bench".into(),
            "10".into(),
            "extra".into(),
        ])
        .is_err());
        assert_eq!(parse_args(["swarm_cli".into()]).unwrap(), CliCommand::Demo);
        assert_eq!(
            parse_args(["swarm_cli".into(), "bench".into()]).unwrap(),
            CliCommand::Bench { steps: 100 }
        );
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

    #[test]
    fn demo_mission_runs_8_drones_with_failover_and_handoff() {
        let report = run_demo_mission();
        assert_eq!(report.active_drones, 6);
        assert_eq!(report.jammed_drones, 2);
        assert_eq!(report.locked_drones.len(), 2);
        assert!(report.cot_xml.contains("<event"));
    }

    fn wgs84_from_local(pos: Vec3) -> (f64, f64, f64) {
        const EARTH_RADIUS_M: f64 = 6_378_137.0;
        let lat_rad = 41.0082_f64.to_radians();
        let d_lat = (pos.y / EARTH_RADIUS_M).to_degrees();
        let cos_lat = lat_rad.cos();
        let d_lon = if cos_lat.abs() < 1e-12 {
            0.0
        } else {
            (pos.x / (EARTH_RADIUS_M * cos_lat)).to_degrees()
        };
        (41.0082 + d_lat, 28.9784 + d_lon, 120.0 + pos.z)
    }

    #[test]
    fn demo_cot_coordinates_match_simulated_drone() {
        let report = run_demo_mission();
        let mut drones = init_demo_drones();
        let zone = JamZone::new(Vec3::new(10.0, 5.0, 0.0), 12.0, 1.0).unwrap();
        let target = Vec3::new(22.0, 4.0, 0.0);
        for step in 0..=20 {
            step_demo_drones(&mut drones, 0.1);
            if step == 10 {
                apply_jamming_failover(&mut drones, &zone);
            }
            if step == 20 {
                apply_vision_handoff(&mut drones, target);
            }
        }
        let pos = drones.iter().find(|d| d.id == "drone-1").unwrap().state.pos;
        let (lat, lon, hae) = wgs84_from_local(pos);
        assert!(report.cot_xml.contains(&format!("lat=\"{lat:.6}\"")));
        assert!(report.cot_xml.contains(&format!("lon=\"{lon:.6}\"")));
        assert!(report.cot_xml.contains(&format!("hae=\"{hae:.2}\"")));
        assert!(!report.cot_xml.contains("time=\"2026-12-04T09:00:00Z\""));
    }

    #[test]
    fn apply_jamming_failover_jams_only_drones_inside_zone() {
        let mut drones = init_demo_drones();
        let zone = JamZone::new(Vec3::new(15.0, 5.0, 0.0), 12.0, 1.0).unwrap();
        let jammed = apply_jamming_failover(&mut drones, &zone);
        let expected_inside = drones
            .iter()
            .filter(|d| zone.contains(d.state.pos).unwrap())
            .count()
            .min(2);
        assert_eq!(jammed, expected_inside);
        for drone in &drones {
            if !zone.contains(drone.state.pos).unwrap() {
                assert!(
                    !drone.jammed,
                    "{} at {:?} is outside jam zone",
                    drone.id, drone.state.pos
                );
            }
        }
    }
}
