//! Astrom-Hagglund relay-feedback PID autotuner.

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TuningRule {
    ZieglerNichols,
    TyreusLuyben,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RelayConfig {
    pub relay_amplitude: f64,
    pub hysteresis: f64,
    pub min_cycles: usize,
    pub rule: TuningRule,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PidGains {
    pub kp: f64,
    pub ki: f64,
    pub kd: f64,
    pub ku: f64,
    pub tu: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AutotuneError {
    InvalidConfig,
    InsufficientCycles,
    ZeroAmplitude,
}

impl RelayConfig {
    pub fn validate(&self) -> Result<(), AutotuneError> {
        if !self.relay_amplitude.is_finite()
            || self.relay_amplitude <= 0.0
            || !self.hysteresis.is_finite()
            || self.hysteresis < 0.0
            || self.min_cycles == 0
        {
            return Err(AutotuneError::InvalidConfig);
        }
        Ok(())
    }
}

pub fn synthesize_gains(ku: f64, tu: f64, rule: TuningRule) -> PidGains {
    let (kp, ki, kd) = match rule {
        TuningRule::ZieglerNichols => (0.6 * ku, 1.2 * ku / tu, 0.075 * ku * tu),
        TuningRule::TyreusLuyben => {
            let kp = ku / 2.2;
            (kp, kp / (2.2 * tu), kp * (tu / 6.3))
        }
    };
    PidGains { kp, ki, kd, ku, tu }
}

pub fn autotune_relay(samples: &[(f64, f64)], cfg: RelayConfig) -> Result<PidGains, AutotuneError> {
    cfg.validate()?;
    let mut high = false;
    let mut crossings = Vec::new();
    let (mut min_y, mut max_y) = (f64::INFINITY, f64::NEG_INFINITY);
    for &(t, y) in samples {
        if !t.is_finite() || !y.is_finite() {
            return Err(AutotuneError::InvalidConfig);
        }
        min_y = min_y.min(y);
        max_y = max_y.max(y);
        if !high && y > cfg.hysteresis {
            high = true;
            crossings.push(t);
        } else if high && y < -cfg.hysteresis {
            high = false;
        }
    }
    if crossings.len() < cfg.min_cycles + 1 {
        return Err(AutotuneError::InsufficientCycles);
    }
    let a = 0.5 * (max_y - min_y);
    if a <= 0.0 {
        return Err(AutotuneError::ZeroAmplitude);
    }
    let tu = (crossings[crossings.len() - 1] - crossings[0]) / (crossings.len() - 1) as f64;
    let ku = (4.0 * cfg.relay_amplitude) / (std::f64::consts::PI * a);
    Ok(synthesize_gains(ku, tu, cfg.rule))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sine_samples(amp: f64, period: f64, cycles: usize) -> Vec<(f64, f64)> {
        (0..=cycles * 40)
            .map(|i| {
                let t = (i as f64) * period / 40.0;
                (t, amp * (2.0 * std::f64::consts::PI * t / period).sin())
            })
            .collect()
    }

    #[test]
    fn zn_and_tl_synthesis_from_sine() {
        let samples = sine_samples(0.5, 2.0, 4);
        let cfg = RelayConfig {
            relay_amplitude: 1.0,
            hysteresis: 0.05,
            min_cycles: 3,
            rule: TuningRule::ZieglerNichols,
        };
        let zn = autotune_relay(&samples, cfg).unwrap();
        assert!((zn.tu - 2.0).abs() < 0.05);
        assert!((zn.ku - 8.0 / std::f64::consts::PI).abs() < 0.05);
        assert!((zn.kp - 0.6 * zn.ku).abs() < 1e-9);
        let tl = autotune_relay(
            &samples,
            RelayConfig {
                rule: TuningRule::TyreusLuyben,
                ..cfg
            },
        )
        .unwrap();
        assert!((tl.kp - tl.ku / 2.2).abs() < 1e-9);
    }

    #[test]
    fn rejects_invalid_config_and_short_data() {
        let bad = RelayConfig {
            relay_amplitude: f64::NAN,
            hysteresis: 0.0,
            min_cycles: 2,
            rule: TuningRule::ZieglerNichols,
        };
        assert_eq!(autotune_relay(&[], bad), Err(AutotuneError::InvalidConfig));
        let ok = RelayConfig {
            relay_amplitude: 1.0,
            hysteresis: 0.1,
            min_cycles: 3,
            rule: TuningRule::ZieglerNichols,
        };
        assert_eq!(
            autotune_relay(&sine_samples(0.5, 2.0, 1), ok),
            Err(AutotuneError::InsufficientCycles)
        );
    }
}
