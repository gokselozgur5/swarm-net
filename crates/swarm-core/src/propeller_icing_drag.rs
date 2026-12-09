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
