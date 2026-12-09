use swarm_core::{orca_step, AgentState, Vec3};

fn agent(pos: Vec3, vel: Vec3, max_speed: f64) -> AgentState {
    AgentState {
        pos,
        vel,
        pref_vel: vel,
        radius: 0.5,
        max_speed,
    }
}

#[test]
fn reaction_is_independent_of_neighbour_max_speed() {
    let a = agent(Vec3::new(0.0, 0.0, 0.0), Vec3::new(5.0, 0.0, 0.0), 5.0);
    let slow = agent(Vec3::new(2.0, 0.0, 0.0), Vec3::default(), 0.5);
    let fast = agent(Vec3::new(2.0, 0.0, 0.0), Vec3::default(), 5.0);
    assert_eq!(orca_step(&a, &[slow], 1.5), orca_step(&a, &[fast], 1.5));
}

#[test]
fn fast_drone_clears_hovering_neighbour_at_offset() {
    for b_max in [0.0, 0.5, 5.0] {
        let mut a = agent(Vec3::new(0.0, 0.0, 0.0), Vec3::new(5.0, 0.0, 0.0), 5.0);
        let b = agent(Vec3::new(6.0, 0.6, 0.0), Vec3::default(), b_max);
        let mut min_d = f64::INFINITY;
        for _ in 0..200 {
            a.vel = orca_step(&a, &[b], 1.5);
            a.pos = a.pos.add(a.vel.scale(0.1));
            min_d = min_d.min(b.pos.sub(a.pos).norm());
        }
        assert!(min_d >= 1.0, "b_max={b_max}: min_d={min_d:.3} < 1.0");
    }
}

#[test]
fn unreachable_neighbour_within_horizon_is_ignored() {
    let a = agent(Vec3::new(0.0, 0.0, 0.0), Vec3::new(1.0, 0.0, 0.0), 5.0);
    let far = agent(Vec3::new(10.0, 0.0, 0.0), Vec3::default(), 5.0);
    assert_eq!(orca_step(&a, &[far], 1.5), a.pref_vel);
}
