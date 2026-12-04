use std::net::UdpSocket;

use swarm_core::{
    assign_tasks, generate_formation, orca_step, separation_vector, AgentState, AvoidanceConfig,
    BeaconAdapter, Bid, CotEvent, CotPoint, FailoverReason, FormationKind, JamZone,
    JammingFilter, TakSender, TelemetryRecorder, Vec3,
};

fn build_fleet_positions(count: usize, spacing: f32) -> Vec<Vec3> {
    generate_formation(FormationKind::Grid, count, spacing, Vec3::ZERO)
}
