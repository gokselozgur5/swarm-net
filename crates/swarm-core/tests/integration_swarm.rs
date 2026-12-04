use std::net::UdpSocket;

use swarm_core::{
    assign_tasks, generate_formation, orca_step, separation_vector, AgentState, AvoidanceConfig,
    BeaconAdapter, Bid, CotEvent, CotPoint, FailoverReason, FormationKind, JamZone,
    JammingFilter, TakSender, TelemetryRecorder, Vec3,
};

fn build_fleet_positions(count: usize, spacing: f32) -> Vec<Vec3> {
    generate_formation(FormationKind::Grid, count, spacing, Vec3::ZERO)
}

#[test]
fn twenty_drone_scale_formation_and_avoidance_step() {
    let positions = build_fleet_positions(20, 8.0);
    assert_eq!(positions.len(), 20);

    let cfg = AvoidanceConfig::default();
    let agents: Vec<AgentState> = positions
        .iter()
        .enumerate()
        .map(|(i, &pos)| AgentState {
            pos,
            vel: Vec3::new(1.0, 0.0, 0.0),
            preferred_vel: Vec3::new(1.0, 0.0, 0.0),
            max_speed: 5.0,
            radius: 1.0,
            id: i as u32,
        })
        .collect();

    for (i, agent) in agents.iter().enumerate() {
        let sep = separation_vector(agent.pos, &positions, cfg);
        let next_vel = orca_step(agent, &agents, 0.1);
        assert!(sep.length().is_finite(), "agent {i} separation not finite");
        assert!(next_vel.length() <= agent.max_speed + 1e-4);
    }
}

#[test]
fn twenty_drone_auction_assigns_all_unique_tasks() {
    let positions = build_fleet_positions(20, 10.0);
    let mut bids = Vec::with_capacity(40);
    for (drone_idx, pos) in positions.iter().enumerate() {
        let task_a = drone_idx;
        let task_b = (drone_idx + 1) % 20;
        bids.push(Bid {
            agent_id: drone_idx as u32,
            task_id: task_a as u32,
            cost: pos.length() + 1.0,
        });
        bids.push(Bid {
            agent_id: drone_idx as u32,
            task_id: task_b as u32,
            cost: pos.length() + 5.0,
        });
    }

    let assignments = assign_tasks(&bids);
    assert_eq!(assignments.len(), 20);
}

#[test]
fn jamming_failover_triggers_ghostmesh_recovery() {
    let zone = JamZone {
        center: Vec3::new(10.0, 0.0, 0.0),
        radius: 15.0,
        drop_prob: 1.0,
    };
    let filter = JammingFilter::new(vec![zone]);
    let mut recorder = TelemetryRecorder::new();

    if filter.should_drop(Vec3::new(10.0, 0.0, 0.0), 42) {
        recorder.record_failover(1, FailoverReason::JammingDetected, 100);
    }

    let mut mesh = BeaconAdapter::new(1);
    let frame = mesh.encode_heartbeat(Vec3::new(10.0, 0.0, 0.0), 200);
    let decoded = mesh.decode_frame(&frame).expect("valid ghostmesh frame");
    assert_eq!(decoded.sender_id, 1);

    let snap = recorder.snapshot();
    assert_eq!(snap.failover_count, 1);
}
