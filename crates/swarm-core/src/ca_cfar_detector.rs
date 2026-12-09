/// Configuration for 1D Cell-Averaging CFAR detector.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CfarConfig {
    pub guard_cells: usize,
    pub training_cells: usize,
    pub pfa: f64,
}

/// Detected target above the adaptive CFAR threshold.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CfarDetection {
    pub index: usize,
    pub signal: f64,
    pub threshold: f64,
}

/// Validation errors for CA-CFAR inputs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CfarError {
    ZeroTrainingCells,
    InvalidPfa,
    NonFiniteInput,
}

/// Compute CA-CFAR threshold multiplier alpha = N * (P_fa^(-1/N) - 1).
pub fn alpha_factor(num_training_cells: usize, pfa: f64) -> f64 {
    let n = num_training_cells as f64;
    n * (pfa.powf(-1.0 / n) - 1.0)
}

/// Validate CFAR configuration and finite signal samples.
pub fn validate_inputs(signal: &[f64], config: &CfarConfig) -> Result<(), CfarError> {
    if config.training_cells == 0 {
        return Err(CfarError::ZeroTrainingCells);
    }
    if !config.pfa.is_finite() || config.pfa <= 0.0 || config.pfa >= 1.0 {
        return Err(CfarError::InvalidPfa);
    }
    if signal.iter().any(|v| !v.is_finite() || *v < 0.0) {
        return Err(CfarError::NonFiniteInput);
    }
    Ok(())
}

/// Run 1D Cell-Averaging CFAR detection over a power/magnitude signal.
pub fn detect_ca_cfar(
    signal: &[f64],
    config: &CfarConfig,
) -> Result<Vec<CfarDetection>, CfarError> {
    validate_inputs(signal, config)?;
    let half_win = config.guard_cells + config.training_cells;
    if signal.len() < 2 * half_win + 1 {
        return Ok(Vec::new());
    }
    let n_train = 2 * config.training_cells;
    let alpha = alpha_factor(n_train, config.pfa);
    let mut detections = Vec::new();
    for i in half_win..(signal.len() - half_win) {
        let left_sum: f64 = signal[i - half_win..i - config.guard_cells].iter().sum();
        let right_sum: f64 = signal[i + config.guard_cells + 1..=i + half_win]
            .iter()
            .sum();
        let threshold = alpha * (left_sum + right_sum) / (n_train as f64);
        if signal[i] > threshold {
            detections.push(CfarDetection {
                index: i,
                signal: signal[i],
                threshold,
            });
        }
    }
    Ok(detections)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn detects_single_target_above_noise() {
        let mut sig = vec![1.0; 21];
        sig[10] = 25.0;
        let cfg = CfarConfig {
            guard_cells: 2,
            training_cells: 4,
            pfa: 1e-3,
        };
        let dets = detect_ca_cfar(&sig, &cfg).unwrap();
        assert_eq!(dets.len(), 1);
        assert_eq!(dets[0].index, 10);
        assert!(dets[0].signal > dets[0].threshold);
    }

    #[test]
    fn rejects_invalid_config_and_non_finite_inputs() {
        let sig = vec![1.0; 10];
        let zero_cfg = CfarConfig {
            guard_cells: 1,
            training_cells: 0,
            pfa: 1e-3,
        };
        assert_eq!(
            detect_ca_cfar(&sig, &zero_cfg),
            Err(CfarError::ZeroTrainingCells)
        );

        let bad_pfa = CfarConfig {
            guard_cells: 1,
            training_cells: 2,
            pfa: 1.0,
        };
        assert_eq!(detect_ca_cfar(&sig, &bad_pfa), Err(CfarError::InvalidPfa));

        let nan_sig = vec![1.0, f64::NAN, 1.0];
        let ok_cfg = CfarConfig {
            guard_cells: 1,
            training_cells: 2,
            pfa: 1e-3,
        };
        assert_eq!(
            detect_ca_cfar(&nan_sig, &ok_cfg),
            Err(CfarError::NonFiniteInput)
        );
    }

    #[test]
    fn handles_short_signal_without_panic() {
        let sig = vec![1.0; 4];
        let cfg = CfarConfig {
            guard_cells: 2,
            training_cells: 4,
            pfa: 1e-3,
        };
        assert!(detect_ca_cfar(&sig, &cfg).unwrap().is_empty());
    }
}
