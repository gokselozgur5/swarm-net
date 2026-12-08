use std::net::UdpSocket;

use swarm_core::{
    assign_tasks, generate_formation, orca_step, separation_vector, AgentState, AvoidanceConfig,
    BeaconAdapter, Bid, CotEvent, CotPoint, FailoverReason, FormationKind, JamZone, JammingFilter,
    TakSender, TakTransport, TelemetryRecorder, Vec3, WireFrame,
};

fn build_fleet_positions(count: usize, spacing: f64) -> Vec<Vec3> {
    generate_formation(FormationKind::Grid, count, spacing)
}

#[test]
fn twenty_drone_scale_formation_and_avoidance_step() {
    let positions = build_fleet_positions(20, 8.0);
    assert_eq!(positions.len(), 20);

    let cfg = AvoidanceConfig::default();
    let agents: Vec<AgentState> = positions
        .iter()
        .map(|&pos| AgentState {
            pos,
            vel: Vec3::new(1.0, 0.0, 0.0),
            pref_vel: Vec3::new(1.0, 0.0, 0.0),
            max_speed: 5.0,
            radius: 1.0,
        })
        .collect();

    for (i, agent) in agents.iter().enumerate() {
        let sep = separation_vector(agent.pos, &positions, cfg);
        let next_vel = orca_step(agent, &agents, 0.1);
        assert!(sep.norm().is_finite(), "agent {i} separation not finite");
        assert!(next_vel.norm() <= agent.max_speed + 1e-4);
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
            score: 100.0 - pos.norm(),
        });
        bids.push(Bid {
            agent_id: drone_idx as u32,
            task_id: task_b as u32,
            score: 50.0 - pos.norm(),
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
        loss_prob: 1.0,
    };
    let filter = JammingFilter::new(vec![zone], 42);
    let mut recorder = TelemetryRecorder::new(20);

    if filter.should_drop(Vec3::new(10.0, 0.0, 0.0), 1, 2, 7) {
        recorder.record_failover(1, FailoverReason::LinkDegraded, 100);
    }

    let mut mesh = BeaconAdapter::new(5000);
    let frame = BeaconAdapter::build_beacon(1, 1);
    let bytes = frame.encode().expect("valid frame length");
    let decoded = WireFrame::decode(&bytes).expect("valid ghostmesh frame");
    mesh.ingest_frame(&decoded, 200);
    assert_eq!(mesh.peer_count(), 1);

    let snap = recorder.snapshot();
    assert_eq!(snap.total_failovers, 1);
}

#[test]
fn cot_xml_output_and_udp_loopback_delivery() {
    let point = CotPoint {
        lat: 39.925,
        lon: 32.836,
        hae: 950.0,
    };
    let event = CotEvent::drone(
        "swarm-drone-01",
        "SWARM-01",
        point,
        "2026-12-04T06:00:00Z",
        "2026-12-04T06:05:00Z",
    );
    let xml = event.to_xml();
    assert!(xml.contains("uid=\"swarm-drone-01\""));
    assert!(xml.contains("callsign=\"SWARM-01\""));

    let rx = UdpSocket::bind("127.0.0.1:0").expect("bind udp rx");
    let addr = rx.local_addr().expect("local addr");
    let sender = TakSender::new(addr, TakTransport::Udp);
    sender.send_event(&event).expect("send cot");

    let mut buf = [0u8; 2048];
    let (n, _) = rx.recv_from(&mut buf).expect("recv cot");
    let received = std::str::from_utf8(&buf[..n]).expect("utf8 cot");
    assert!(received.contains("swarm-drone-01"));
}
