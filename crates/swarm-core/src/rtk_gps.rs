//! RTK GPS fix quality and RTCM3 baseline validation primitives.

/// RTK positioning fix mode ordered by precision.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum RtkFixMode {
    NoFix,
    Single,
    Dgps,
    RtkFloat,
    RtkFixed,
}

/// Errors produced by RTK GPS validation.
#[derive(Debug, Clone, PartialEq)]
pub enum RtkError {
    InsufficientFixMode {
        mode: RtkFixMode,
        required: RtkFixMode,
    },
    StaleCorrections {
        age_ms: u64,
        max_age_ms: u64,
    },
    InsufficientSatellites {
        count: u8,
        min_required: u8,
    },
    ExcessiveHdop {
        hdop: f64,
        max_hdop: f64,
    },
    BaselineTooLong {
        baseline_m: f64,
        max_m: f64,
    },
}

/// Configuration thresholds for RTK precision readiness.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RtkConfig {
    pub min_fix_mode: RtkFixMode,
    pub max_rtcm_age_ms: u64,
    pub min_satellites: u8,
    pub max_hdop: f64,
    pub max_baseline_m: f64,
}

impl Default for RtkConfig {
    fn default() -> Self {
        Self {
            min_fix_mode: RtkFixMode::RtkFixed,
            max_rtcm_age_ms: 2_000,
            min_satellites: 8,
            max_hdop: 1.5,
            max_baseline_m: 20_000.0,
        }
    }
}

/// Snapshot of an RTK GPS solution.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RtkSolution {
    pub mode: RtkFixMode,
    pub satellites: u8,
    pub hdop: f64,
    pub rtcm_age_ms: u64,
    pub baseline_m: f64,
}

/// Validates an RTK solution against configured precision thresholds.
pub fn validate_solution(sol: &RtkSolution, cfg: &RtkConfig) -> Result<(), RtkError> {
    if sol.mode < cfg.min_fix_mode {
        return Err(RtkError::InsufficientFixMode {
            mode: sol.mode,
            required: cfg.min_fix_mode,
        });
    }
    if sol.rtcm_age_ms > cfg.max_rtcm_age_ms {
        return Err(RtkError::StaleCorrections {
            age_ms: sol.rtcm_age_ms,
            max_age_ms: cfg.max_rtcm_age_ms,
        });
    }
    if sol.satellites < cfg.min_satellites {
        return Err(RtkError::InsufficientSatellites {
            count: sol.satellites,
            min_required: cfg.min_satellites,
        });
    }
    if !(sol.hdop.is_finite()
        && cfg.max_hdop.is_finite()
        && sol.hdop >= 0.0
        && sol.hdop <= cfg.max_hdop)
    {
        return Err(RtkError::ExcessiveHdop {
            hdop: sol.hdop,
            max_hdop: cfg.max_hdop,
        });
    }
    if !(sol.baseline_m.is_finite()
        && cfg.max_baseline_m.is_finite()
        && sol.baseline_m >= 0.0
        && sol.baseline_m <= cfg.max_baseline_m)
    {
        return Err(RtkError::BaselineTooLong {
            baseline_m: sol.baseline_m,
            max_m: cfg.max_baseline_m,
        });
    }
    Ok(())
}

/// Estimates horizontal accuracy in meters from fix mode and HDOP.
pub fn estimated_accuracy_m(mode: RtkFixMode, hdop: f64) -> f64 {
    if !hdop.is_finite() || hdop < 0.0 {
        return f64::INFINITY;
    }
    let base = match mode {
        RtkFixMode::RtkFixed => 0.015,
        RtkFixMode::RtkFloat => 0.25,
        RtkFixMode::Dgps => 0.80,
        RtkFixMode::Single => 2.50,
        RtkFixMode::NoFix => f64::INFINITY,
    };
    base * hdop.max(0.5)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn nominal_solution() -> RtkSolution {
        RtkSolution {
            mode: RtkFixMode::RtkFixed,
            satellites: 14,
            hdop: 0.8,
            rtcm_age_ms: 400,
            baseline_m: 1_200.0,
        }
    }

    #[test]
    fn test_validate_solution_nominal() {
        let cfg = RtkConfig::default();
        assert_eq!(validate_solution(&nominal_solution(), &cfg), Ok(()));
    }

    #[test]
    fn test_validate_solution_stale_rtcm() {
        let cfg = RtkConfig::default();
        let mut sol = nominal_solution();
        sol.rtcm_age_ms = 2_500;
        assert_eq!(
            validate_solution(&sol, &cfg),
            Err(RtkError::StaleCorrections {
                age_ms: 2_500,
                max_age_ms: 2_000
            })
        );
    }

    #[test]
    fn test_validate_solution_low_sats_and_accuracy() {
        let cfg = RtkConfig::default();
        let mut sol = nominal_solution();
        sol.satellites = 5;
        assert!(matches!(
            validate_solution(&sol, &cfg),
            Err(RtkError::InsufficientSatellites { .. })
        ));
        assert!(estimated_accuracy_m(RtkFixMode::RtkFixed, 0.8) < 0.02);
        assert!(estimated_accuracy_m(RtkFixMode::NoFix, 1.0).is_infinite());
    }

    #[test]
    fn test_validate_solution_rejects_non_fixed_modes() {
        let cfg = RtkConfig::default();
        for mode in [
            RtkFixMode::NoFix,
            RtkFixMode::Single,
            RtkFixMode::Dgps,
            RtkFixMode::RtkFloat,
        ] {
            let mut sol = nominal_solution();
            sol.mode = mode;
            assert_eq!(
                validate_solution(&sol, &cfg),
                Err(RtkError::InsufficientFixMode {
                    mode,
                    required: RtkFixMode::RtkFixed,
                })
            );
        }

        let float_cfg = RtkConfig {
            min_fix_mode: RtkFixMode::RtkFloat,
            ..RtkConfig::default()
        };
        let mut float_sol = nominal_solution();
        float_sol.mode = RtkFixMode::RtkFloat;
        assert_eq!(validate_solution(&float_sol, &float_cfg), Ok(()));
    }

    #[test]
    fn test_validate_solution_rejects_non_finite_and_negative_metrics() {
        let cfg = RtkConfig::default();
        for hdop in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY, -3.0] {
            let mut sol = nominal_solution();
            sol.hdop = hdop;
            assert!(matches!(
                validate_solution(&sol, &cfg),
                Err(RtkError::ExcessiveHdop { .. })
            ));
        }
        for baseline_m in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY, -5.0] {
            let mut sol = nominal_solution();
            sol.baseline_m = baseline_m;
            assert!(matches!(
                validate_solution(&sol, &cfg),
                Err(RtkError::BaselineTooLong { .. })
            ));
        }
        let nan_hdop_cfg = RtkConfig {
            max_hdop: f64::NAN,
            ..cfg
        };
        assert!(matches!(
            validate_solution(&nominal_solution(), &nan_hdop_cfg),
            Err(RtkError::ExcessiveHdop { .. })
        ));
        let nan_base_cfg = RtkConfig {
            max_baseline_m: f64::NAN,
            ..cfg
        };
        assert!(matches!(
            validate_solution(&nominal_solution(), &nan_base_cfg),
            Err(RtkError::BaselineTooLong { .. })
        ));
    }

    #[test]
    fn test_estimated_accuracy_rejects_non_finite_and_negative_hdop() {
        for hdop in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY, -3.0] {
            assert!(estimated_accuracy_m(RtkFixMode::RtkFixed, hdop).is_infinite());
        }
    }
}
