/// Supported Savitzky-Golay window lengths (quadratic polynomial).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SavgolWindow {
    Five = 5,
    Seven = 7,
}

impl SavgolWindow {
    /// Converts a raw window size into a supported `SavgolWindow`.
    pub fn from_usize(size: usize) -> Result<Self, SavgolError> {
        match size {
            5 => Ok(Self::Five),
            7 => Ok(Self::Seven),
            other => Err(SavgolError::InvalidWindowSize(other)),
        }
    }
}

/// Errors returned by Savitzky-Golay smoothing and differentiation.
#[derive(Debug, Clone, PartialEq)]
pub enum SavgolError {
    InvalidWindowSize(usize),
    NonPositiveDt(f64),
    NonFiniteInput,
}

/// Smoothed signal and first-derivative estimate from Savitzky-Golay FIR filtering.
#[derive(Debug, Clone, PartialEq)]
pub struct SavgolResult {
    pub smoothed: Vec<f64>,
    pub derivative: Vec<f64>,
}

/// Validates input samples and sample interval `dt` before filtering.
pub fn validate_savgol_inputs(samples: &[f64], dt: f64) -> Result<(), SavgolError> {
    if !dt.is_finite() || dt <= 0.0 {
        return Err(SavgolError::NonPositiveDt(dt));
    }
    if samples.iter().any(|v| !v.is_finite()) {
        return Err(SavgolError::NonFiniteInput);
    }
    Ok(())
}

const SG5_SMOOTH: [f64; 5] = [
    -3.0 / 35.0,
    12.0 / 35.0,
    17.0 / 35.0,
    12.0 / 35.0,
    -3.0 / 35.0,
];
const SG5_DERIV: [f64; 5] = [-0.2, -0.1, 0.0, 0.1, 0.2];
const SG7_SMOOTH: [f64; 7] = [
    -2.0 / 21.0,
    3.0 / 21.0,
    6.0 / 21.0,
    7.0 / 21.0,
    6.0 / 21.0,
    3.0 / 21.0,
    -2.0 / 21.0,
];
const SG7_DERIV: [f64; 7] = [
    -3.0 / 28.0,
    -2.0 / 28.0,
    -1.0 / 28.0,
    0.0,
    1.0 / 28.0,
    2.0 / 28.0,
    3.0 / 28.0,
];

/// Applies 5-point or 7-point quadratic Savitzky-Golay smoothing and 1st-derivative FIR filtering.
pub fn savitzky_golay_smooth(
    samples: &[f64],
    window: SavgolWindow,
    dt: f64,
) -> Result<SavgolResult, SavgolError> {
    validate_savgol_inputs(samples, dt)?;
    let n = samples.len();
    if n == 0 {
        return Ok(SavgolResult {
            smoothed: Vec::new(),
            derivative: Vec::new(),
        });
    }
    let (smooth_k, deriv_k, half): (&[f64], &[f64], isize) = match window {
        SavgolWindow::Five => (&SG5_SMOOTH, &SG5_DERIV, 2),
        SavgolWindow::Seven => (&SG7_SMOOTH, &SG7_DERIV, 3),
    };
    let mut smoothed = Vec::with_capacity(n);
    let mut derivative = Vec::with_capacity(n);
    for i in 0..n {
        let mut s_acc = 0.0;
        let mut d_acc = 0.0;
        for (k_idx, offset) in (-half..=half).enumerate() {
            let idx = (i as isize + offset).clamp(0, (n - 1) as isize) as usize;
            s_acc += smooth_k[k_idx] * samples[idx];
            d_acc += deriv_k[k_idx] * samples[idx];
        }
        smoothed.push(s_acc);
        derivative.push(d_acc / dt);
    }
    Ok(SavgolResult {
        smoothed,
        derivative,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_quadratic_preservation_and_derivative_5pt() {
        let dt = 0.5;
        let samples: Vec<f64> = (0..10)
            .map(|i| {
                let t = i as f64 * dt;
                t * t + 2.0 * t + 1.0
            })
            .collect();
        let res = savitzky_golay_smooth(&samples, SavgolWindow::Five, dt).unwrap();
        for i in 2..8 {
            let t = i as f64 * dt;
            assert!((res.smoothed[i] - samples[i]).abs() < 1e-10);
            assert!((res.derivative[i] - (2.0 * t + 2.0)).abs() < 1e-10);
        }
    }

    #[test]
    fn test_quadratic_preservation_and_derivative_7pt() {
        let dt = 0.25;
        let samples: Vec<f64> = (0..12)
            .map(|i| {
                let t = i as f64 * dt;
                3.0 * t * t - t + 5.0
            })
            .collect();
        let res = savitzky_golay_smooth(&samples, SavgolWindow::Seven, dt).unwrap();
        for i in 3..9 {
            let t = i as f64 * dt;
            assert!((res.smoothed[i] - samples[i]).abs() < 1e-10);
            assert!((res.derivative[i] - (6.0 * t - 1.0)).abs() < 1e-10);
        }
    }

    #[test]
    fn test_error_guards() {
        assert_eq!(
            SavgolWindow::from_usize(3),
            Err(SavgolError::InvalidWindowSize(3))
        );
        assert_eq!(
            savitzky_golay_smooth(&[1.0, 2.0], SavgolWindow::Five, 0.0),
            Err(SavgolError::NonPositiveDt(0.0))
        );
        assert_eq!(
            savitzky_golay_smooth(&[1.0, f64::NAN], SavgolWindow::Five, 0.1),
            Err(SavgolError::NonFiniteInput)
        );
        let empty = savitzky_golay_smooth(&[], SavgolWindow::Five, 0.1).unwrap();
        assert!(empty.smoothed.is_empty() && empty.derivative.is_empty());
    }
}
