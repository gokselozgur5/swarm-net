use swarm_core::{PidConfig, PidController};

fn settle(cfg: PidConfig) -> (f64, f64) {
    let (mut pid, mut x, mut u) = (PidController::new(cfg), 0.0_f64, 0.0_f64);
    for _ in 0..200_000 {
        u = pid.update(1.0, x, 0.01);
        x += (u - 2.0) * 0.01;
    }
    (x, u)
}

#[test]
fn pi_loop_rejects_disturbance_with_small_ki() {
    let (x, _u) = settle(PidConfig::new(1.0, 0.2, 0.0, 5.0));
    assert!((x - 1.0).abs() < 1e-3, "expected x ~= 1.0, got {x:.4}");
}

#[test]
fn high_ki_integral_term_never_exceeds_output_range() {
    let mut pid = PidController::new(PidConfig::new(0.0, 10.0, 0.0, 5.0));
    // Saturate the integral accumulator with a large positive error.
    let saturated = pid.update(10.0, 0.0, 1.0);
    assert!((saturated - 5.0).abs() < 1e-9);
    // A small negative error must immediately pull output below max_output.
    let recovered = pid.update(-0.2, 0.0, 1.0);
    assert!(
        (recovered - 3.0).abs() < 1e-9,
        "expected integral to desaturate to 3.0, got {recovered:.4}"
    );
}
