#[derive(Debug, Clone, Copy, PartialEq)]
pub enum MagGuardError {
    InvalidSample,
    InvalidConfig,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MagSample {
    pub bx: f64,
    pub by: f64,
    pub bz: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MagGuardConfig {
    pub ref_norm_ut: f64,
    pub max_norm_rel_dev: f64,
    pub ref_dip_deg: f64,
    pub max_dip_dev_deg: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MagGuardResult {
    pub norm_ut: f64,
    pub dip_deg: f64,
    pub norm_rel_dev: f64,
    pub dip_dev_deg: f64,
    pub is_emi_anomaly: bool,
}

pub fn validate_config(cfg: &MagGuardConfig) -> Result<(), MagGuardError> {
    let vals = [
        cfg.ref_norm_ut,
        cfg.max_norm_rel_dev,
        cfg.ref_dip_deg,
        cfg.max_dip_dev_deg,
    ];
    if vals.iter().any(|v| !v.is_finite())
        || cfg.ref_norm_ut <= 0.0
        || cfg.max_norm_rel_dev < 0.0
        || cfg.max_dip_dev_deg < 0.0
        || cfg.ref_dip_deg.abs() > 90.0
    {
        return Err(MagGuardError::InvalidConfig);
    }
    Ok(())
}

pub fn validate_sample(sample: &MagSample) -> Result<(), MagGuardError> {
    if !sample.bx.is_finite() || !sample.by.is_finite() || !sample.bz.is_finite() {
        return Err(MagGuardError::InvalidSample);
    }
    Ok(())
}

pub fn evaluate_mag_sample(
    sample: &MagSample,
    cfg: &MagGuardConfig,
) -> Result<MagGuardResult, MagGuardError> {
    validate_config(cfg)?;
    validate_sample(sample)?;

    let horiz = sample.bx.hypot(sample.by);
    let norm_ut = horiz.hypot(sample.bz);
    if norm_ut == 0.0 {
        return Ok(MagGuardResult {
            norm_ut: 0.0,
            dip_deg: 0.0,
            norm_rel_dev: 1.0,
            dip_dev_deg: cfg.ref_dip_deg.abs(),
            is_emi_anomaly: true,
        });
    }

    let dip_deg = sample.bz.atan2(horiz).to_degrees();
    let norm_rel_dev = (norm_ut - cfg.ref_norm_ut).abs() / cfg.ref_norm_ut;
    let dip_dev_deg = (dip_deg - cfg.ref_dip_deg).abs();
    let is_emi_anomaly = norm_rel_dev > cfg.max_norm_rel_dev || dip_dev_deg > cfg.max_dip_dev_deg;

    Ok(MagGuardResult {
        norm_ut,
        dip_deg,
        norm_rel_dev,
        dip_dev_deg,
        is_emi_anomaly,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn default_cfg() -> MagGuardConfig {
        MagGuardConfig {
            ref_norm_ut: 50.0,
            max_norm_rel_dev: 0.15,
            ref_dip_deg: 60.0,
            max_dip_dev_deg: 10.0,
        }
    }

    #[test]
    fn nominal_sample_passes() {
        let s = MagSample {
            bx: 25.0,
            by: 0.0,
            bz: 43.30127,
        };
        let res = evaluate_mag_sample(&s, &default_cfg()).unwrap();
        assert!(!res.is_emi_anomaly);
        assert!((res.norm_ut - 50.0).abs() < 1e-3);
        assert!((res.dip_deg - 60.0).abs() < 1e-3);
    }

    #[test]
    fn norm_and_dip_anomalies_flagged() {
        let high_norm = MagSample {
            bx: 35.0,
            by: 0.0,
            bz: 60.62,
        };
        assert!(
            evaluate_mag_sample(&high_norm, &default_cfg())
                .unwrap()
                .is_emi_anomaly
        );

        let bad_dip = MagSample {
            bx: 45.0,
            by: 0.0,
            bz: 21.8,
        };
        assert!(
            evaluate_mag_sample(&bad_dip, &default_cfg())
                .unwrap()
                .is_emi_anomaly
        );

        let zero = MagSample {
            bx: 0.0,
            by: 0.0,
            bz: 0.0,
        };
        assert!(
            evaluate_mag_sample(&zero, &default_cfg())
                .unwrap()
                .is_emi_anomaly
        );
    }

    #[test]
    fn invalid_inputs_rejected() {
        let nan_s = MagSample {
            bx: f64::NAN,
            by: 0.0,
            bz: 10.0,
        };
        assert_eq!(
            evaluate_mag_sample(&nan_s, &default_cfg()),
            Err(MagGuardError::InvalidSample)
        );

        let mut bad_cfg = default_cfg();
        bad_cfg.ref_norm_ut = 0.0;
        let ok_s = MagSample {
            bx: 25.0,
            by: 0.0,
            bz: 43.3,
        };
        assert_eq!(
            evaluate_mag_sample(&ok_s, &bad_cfg),
            Err(MagGuardError::InvalidConfig)
        );
    }
}
