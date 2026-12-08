use swarm_core::monte_carlo::{run_monte_carlo, MonteCarloConfig};

#[test]
fn rejects_nonfinite_threshold_before_running_trials() {
    for threshold in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        let config = MonteCarloConfig {
            num_trials: 100,
            seed: 1,
            failure_threshold: threshold,
        };
        let mut calls = 0;
        let result = run_monte_carlo(&config, |_| {
            calls += 1;
            1e9
        });
        assert!(result.is_err());
        assert_eq!(calls, 0);
    }
}

#[test]
fn rejects_runs_with_nonfinite_outcomes() {
    for outcomes in [
        vec![5.0, f64::NAN, 5.0, f64::NAN],
        vec![f64::NAN; 100],
        vec![f64::INFINITY],
        vec![f64::NEG_INFINITY],
    ] {
        let config = MonteCarloConfig {
            num_trials: outcomes.len(),
            seed: 1,
            failure_threshold: 1.0,
        };
        let mut values = outcomes.into_iter();
        assert!(run_monte_carlo(&config, |_| values.next().unwrap()).is_err());
    }
}
