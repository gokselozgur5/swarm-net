use swarm_core::{PidConfig, PidController, PidError};

#[test]
fn try_new_rejects_nan_and_inverted_limits() {
    assert_eq!(
        PidController::try_new(PidConfig::new(1.0, 0.1, 0.0, f64::NAN)).unwrap_err(),
        PidError::InvalidOutputLimits
    );
    let inverted = PidConfig {
        output_min: 5.0,
        output_max: -5.0,
        ..PidConfig::new(1.0, 0.0, 0.0, 5.0)
    };
    assert_eq!(
        PidController::try_new(inverted).unwrap_err(),
        PidError::InvalidOutputLimits
    );
    let neg_int = PidConfig {
        integral_limit: -1.0,
        ..PidConfig::new(1.0, 0.1, 0.0, 5.0)
    };
    assert_eq!(
        PidController::try_new(neg_int).unwrap_err(),
        PidError::InvalidIntegralLimit
    );
}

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
