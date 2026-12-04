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
