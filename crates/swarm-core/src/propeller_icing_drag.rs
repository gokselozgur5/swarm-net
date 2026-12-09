//! Propeller icing drag and hover-margin safety estimator.

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct IcingDragConfig {
    pub accretion_rate_coeff: f64,
    pub drag_penalty_coeff: f64,
    pub power_penalty_coeff: f64,
    pub min_hover_margin_ratio: f64,
    pub icing_temp_upper_c: f64,
    pub icing_temp_lower_c: f64,
}

impl Default for IcingDragConfig {
    fn default() -> Self {
        Self {
            accretion_rate_coeff: 0.08,
            drag_penalty_coeff: 0.45,
            power_penalty_coeff: 0.65,
            min_hover_margin_ratio: 0.15,
            icing_temp_upper_c: 2.0,
            icing_temp_lower_c: -20.0,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct IcingDragEstimate {
    pub ice_thickness_mm: f64,
    pub drag_factor: f64,
    pub power_penalty_factor: f64,
    pub effective_hover_margin: f64,
    pub safety_alert: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum IcingDragError {
    NonFiniteInput,
    NegativeInput,
}

pub fn validate_inputs(
    lwc_g_m3: f64,
    exposure_s: f64,
    temp_c: f64,
    base_hover_margin: f64,
) -> Result<(), IcingDragError> {
    if !lwc_g_m3.is_finite()
        || !exposure_s.is_finite()
        || !temp_c.is_finite()
        || !base_hover_margin.is_finite()
    {
        return Err(IcingDragError::NonFiniteInput);
    }
    if lwc_g_m3 < 0.0 || exposure_s < 0.0 || base_hover_margin < 0.0 {
        return Err(IcingDragError::NegativeInput);
    }
    Ok(())
}

pub fn estimate_icing_drag(
    lwc_g_m3: f64,
    exposure_s: f64,
    temp_c: f64,
    base_hover_margin: f64,
    config: &IcingDragConfig,
) -> Result<IcingDragEstimate, IcingDragError> {
    validate_inputs(lwc_g_m3, exposure_s, temp_c, base_hover_margin)?;

    let in_icing_band =
        temp_c <= config.icing_temp_upper_c && temp_c >= config.icing_temp_lower_c;
    let ice_thickness_mm = if in_icing_band {
        config.accretion_rate_coeff * lwc_g_m3 * (exposure_s / 60.0)
    } else {
        0.0
    };

    let drag_factor = 1.0 + config.drag_penalty_coeff * ice_thickness_mm;
    let power_penalty_factor = 1.0 + config.power_penalty_coeff * ice_thickness_mm;
    let effective_hover_margin = (base_hover_margin / power_penalty_factor).max(0.0);
    let safety_alert = effective_hover_margin < config.min_hover_margin_ratio;

    Ok(IcingDragEstimate {
        ice_thickness_mm,
        drag_factor,
        power_penalty_factor,
        effective_hover_margin,
        safety_alert,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_clean_outside_icing_band() {
        let cfg = IcingDragConfig::default();
        let est = estimate_icing_drag(1.0, 300.0, 10.0, 0.35, &cfg).unwrap();
        assert_eq!(est.ice_thickness_mm, 0.0);
        assert_eq!(est.drag_factor, 1.0);
        assert_eq!(est.power_penalty_factor, 1.0);
        assert!(!est.safety_alert);
    }

    #[test]
    fn test_icing_degrades_margin_and_alerts() {
        let cfg = IcingDragConfig::default();
        let est = estimate_icing_drag(2.0, 600.0, -5.0, 0.22, &cfg).unwrap();
        assert!(est.ice_thickness_mm > 1.0);
        assert!(est.drag_factor > 1.0);
        assert!(est.power_penalty_factor > 1.0);
        assert!(est.effective_hover_margin < 0.15);
        assert!(est.safety_alert);
    }

    #[test]
    fn test_invalid_inputs_rejected() {
        let cfg = IcingDragConfig::default();
        assert_eq!(
            estimate_icing_drag(f64::NAN, 10.0, -2.0, 0.3, &cfg),
            Err(IcingDragError::NonFiniteInput)
        );
        assert_eq!(
            estimate_icing_drag(-0.1, 10.0, -2.0, 0.3, &cfg),
            Err(IcingDragError::NegativeInput)
        );
    }
}
