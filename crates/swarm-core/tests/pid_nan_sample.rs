use swarm_core::{PidConfig, PidController};

#[test]
fn non_finite_measurement_does_not_poison_later_outputs() {
    let mut pid = PidController::new(PidConfig::new(1.0, 0.5, 0.1, 10.0));
    let mut clean = PidController::new(PidConfig::new(1.0, 0.5, 0.1, 10.0));
    assert!((pid.update(1.0, 0.0, 0.1) - clean.update(1.0, 0.0, 0.1)).abs() < 1e-9);
    assert_eq!(pid.update(1.0, f64::NAN, 0.1), 0.0);
    assert_eq!(pid.update(1.0, f64::INFINITY, 0.1), 0.0);
    assert!((pid.update(1.0, 0.0, 0.1) - clean.update(1.0, 0.0, 0.1)).abs() < 1e-9);
}

#[test]
fn non_finite_setpoint_does_not_poison_later_outputs() {
    let mut pid = PidController::new(PidConfig::new(1.0, 0.5, 0.1, 10.0));
    let mut clean = PidController::new(PidConfig::new(1.0, 0.5, 0.1, 10.0));
    assert_eq!(pid.update(f64::NAN, 0.0, 0.1), 0.0);
    assert_eq!(pid.update(f64::NEG_INFINITY, 0.0, 0.1), 0.0);
    assert!((pid.update(1.0, 0.0, 0.1) - clean.update(1.0, 0.0, 0.1)).abs() < 1e-9);
}
