use swarm_core::monte_carlo::{run_monte_carlo, MonteCarloConfig};

#[test]
fn nearest_rank_percentiles_stay_ordered_at_small_sample_sizes() {
    for num_trials in 1..=128 {
        let config = MonteCarloConfig {
            num_trials,
            seed: 1,
            failure_threshold: 2000.0,
        };
        let mut outcomes = (1..=num_trials).rev().map(|rank| (10 * rank) as f64);
        let report = run_monte_carlo(&config, |_| outcomes.next().unwrap()).unwrap();
        let rank = |percent: usize| (num_trials * percent).div_ceil(100);
        assert_eq!(report.p50, (10 * rank(50)) as f64);
        assert_eq!(report.p95, (10 * rank(95)) as f64);
        assert!(report.min <= report.p50 && report.p50 <= report.p95 && report.p95 <= report.max);
    }
}
