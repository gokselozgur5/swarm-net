use swarm_core::{PidConfig, PidController};

#[test]
fn nan_max_output_does_not_panic_on_update() {
    let mut pid = PidController::new(PidConfig::new(1.0, 0.1, 0.0, f64::NAN));
    let out = pid.update(1.0, 0.0, 0.1);
    assert!(out.is_finite() || out.is_nan());
}

#[test]
fn inverted_output_limits_do_not_panic_on_update() {
    let cfg = PidConfig {
        output_min: 5.0,
        output_max: -5.0,
        ..PidConfig::new(1.0, 0.0, 0.0, 5.0)
    };
    let mut pid = PidController::new(cfg);
    let _ = pid.update(1.0, 0.0, 0.1);
}
