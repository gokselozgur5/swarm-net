//! Monte Carlo mission simulation and risk estimation.

#[derive(Debug, Clone, PartialEq)]
pub enum MonteCarloError {
    ZeroTrials,
    InvalidSeed,
    NonFiniteThreshold,
    NonFiniteOutcome,
}

#[derive(Debug, Clone, PartialEq)]
pub struct MonteCarloConfig {
    pub num_trials: usize,
    pub seed: u64,
    pub failure_threshold: f64,
}

#[derive(Debug, Clone, PartialEq)]
pub struct TrialOutcome {
    pub value: f64,
    pub failed: bool,
}

#[derive(Debug, Clone, PartialEq)]
pub struct MonteCarloSummary {
    pub trials: usize,
    pub mean: f64,
    pub std_dev: f64,
    pub min: f64,
    pub max: f64,
    /// Nearest-rank 50th percentile.
    pub p50: f64,
    /// Nearest-rank 95th percentile.
    pub p95: f64,
    pub failure_prob: f64,
}

pub struct XorShift64 {
    state: u64,
}

impl XorShift64 {
    pub fn new(seed: u64) -> Result<Self, MonteCarloError> {
        if seed == 0 {
            return Err(MonteCarloError::InvalidSeed);
        }
        Ok(Self { state: seed })
    }

    pub fn next_u64(&mut self) -> u64 {
        let mut x = self.state;
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        self.state = x;
        x
    }

    pub fn next_f64(&mut self) -> f64 {
        (self.next_u64() >> 11) as f64 / ((1u64 << 53) as f64)
    }
}

pub fn run_monte_carlo<F>(
    config: &MonteCarloConfig,
    mut trial_fn: F,
) -> Result<MonteCarloSummary, MonteCarloError>
where
    F: FnMut(&mut XorShift64) -> f64,
{
    if config.num_trials == 0 {
        return Err(MonteCarloError::ZeroTrials);
    }
    let mut rng = XorShift64::new(config.seed)?;
    if !config.failure_threshold.is_finite() {
        return Err(MonteCarloError::NonFiniteThreshold);
    }
    let mut values = Vec::with_capacity(config.num_trials);
    let mut failures = 0usize;
    for _ in 0..config.num_trials {
        let v = trial_fn(&mut rng);
        if !v.is_finite() {
            return Err(MonteCarloError::NonFiniteOutcome);
        }
        if v >= config.failure_threshold {
            failures += 1;
        }
        values.push(v);
    }
    values.sort_by(|a, b| a.total_cmp(b));
    let n = values.len() as f64;
    let mean = values.iter().sum::<f64>() / n;
    let var = values.iter().map(|v| (v - mean).powi(2)).sum::<f64>() / n;
    // Count down from the last index to avoid multiplying the sample count.
    let last = values.len() - 1;
    let p50 = values[last - values.len() / 2];
    let p95 = values[last - values.len() / 20];
    Ok(MonteCarloSummary {
        trials: config.num_trials,
        mean,
        std_dev: var.sqrt(),
        min: values[0],
        max: values[values.len() - 1],
        p50,
        p95,
        failure_prob: failures as f64 / n,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_zero_trials_and_zero_seed() {
        let cfg0 = MonteCarloConfig {
            num_trials: 0,
            seed: 1,
            failure_threshold: 0.5,
        };
        assert_eq!(
            run_monte_carlo(&cfg0, |_| 0.0),
            Err(MonteCarloError::ZeroTrials)
        );
        let cfg_seed = MonteCarloConfig {
            num_trials: 10,
            seed: 0,
            failure_threshold: 0.5,
        };
        assert_eq!(
            run_monte_carlo(&cfg_seed, |_| 0.0),
            Err(MonteCarloError::InvalidSeed)
        );
    }

    #[test]
    fn deterministic_summary_and_failure_prob() {
        let cfg = MonteCarloConfig {
            num_trials: 1000,
            seed: 42,
            failure_threshold: 0.8,
        };
        let s1 = run_monte_carlo(&cfg, |rng| rng.next_f64()).unwrap();
        let s2 = run_monte_carlo(&cfg, |rng| rng.next_f64()).unwrap();
        assert_eq!(s1, s2);
        assert!(s1.mean > 0.45 && s1.mean < 0.55);
        assert!(s1.p50 <= s1.p95 && s1.min <= s1.p50 && s1.p95 <= s1.max);
        assert!(s1.failure_prob > 0.15 && s1.failure_prob < 0.25);
    }
}
