use swarm_core::{orca_step, AgentState, Vec3};

fn drone(p: (f64, f64), v: (f64, f64), pref: (f64, f64)) -> AgentState {
    AgentState {
        pos: Vec3::new(p.0, p.1, 0.0),
        vel: Vec3::new(v.0, v.1, 0.0),
        pref_vel: Vec3::new(pref.0, pref.1, 0.0),
        radius: 0.5,
        max_speed: 2.0,
    }
}

fn min_dist(mut a: AgentState, mut b: AgentState) -> f64 {
    let mut min_d = f64::INFINITY;
    for _ in 0..100 {
        let (va, vb) = (orca_step(&a, &[b], 2.0), orca_step(&b, &[a], 2.0));
        (a.vel, b.vel) = (va, vb);
        a.pos = a.pos.add(va.scale(0.1));
        b.pos = b.pos.add(vb.scale(0.1));
        min_d = min_d.min(b.pos.sub(a.pos).norm());
    }
    min_d
}

#[test]
fn converging_scenarios_keep_contact_distance() {
    let cases = [
        ("head-on", (0.0, 0.0), (2.0, 0.0), (10.0, 0.0), (-2.0, 0.0)),
        ("crossing", (-5.0, 0.0), (2.0, 0.0), (0.0, -5.0), (0.0, 2.0)),
        ("offset", (0.0, 0.0), (2.0, 0.0), (10.0, 0.1), (-2.0, 0.0)),
        ("hover", (0.0, 0.0), (2.0, 0.0), (5.0, 0.0), (0.0, 0.0)),
    ];
    for (name, pa, prefa, pb, prefb) in cases {
        let d = min_dist(drone(pa, (0.0, 0.0), prefa), drone(pb, (0.0, 0.0), prefb));
        assert!(d >= 1.0, "{name} overlapped: {d:.4} < 1.0");
    }
}

#[test]
fn closing_outside_contact_deflects_and_separating_is_unchanged() {
    let a = drone((0.0, 0.0), (2.0, 0.0), (2.0, 0.0));
    let b = drone((3.0, 0.0), (-2.0, 0.0), (-2.0, 0.0));
    assert!(orca_step(&a, &[b], 2.0).x < a.pref_vel.x);
    let c = drone((0.0, 0.0), (-2.0, 0.0), (-2.0, 0.0));
    let d = drone((3.0, 0.0), (2.0, 0.0), (2.0, 0.0));
    assert_eq!(orca_step(&c, &[d], 2.0), c.pref_vel);
}
