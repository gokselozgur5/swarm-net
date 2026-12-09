/// Errors returned by glide-slope reachability calculations.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GlideSlopeError {
    InvalidLdRatio,
    InvalidAirspeed,
    InvalidAltitude,
    InvalidHeadwind,
    InvalidDistance,
}

/// Configuration for unpowered fixed-wing glide calculations.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GlideSlopeConfig {
    pub ld_ratio: f64,
    pub airspeed_mps: f64,
    pub headwind_mps: f64,
}

/// Result of a glide-slope reachability and margin evaluation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GlideSlopeResult {
    pub glide_range_m: f64,
    pub required_altitude_m: f64,
    pub arrival_margin_m: f64,
    pub reachable: bool,
}

/// Validates glide configuration parameters.
pub fn validate_glide_config(cfg: &GlideSlopeConfig) -> Result<(), GlideSlopeError> {
    if !cfg.ld_ratio.is_finite() || cfg.ld_ratio <= 0.0 {
        return Err(GlideSlopeError::InvalidLdRatio);
    }
    if !cfg.airspeed_mps.is_finite() || cfg.airspeed_mps <= 0.0 {
        return Err(GlideSlopeError::InvalidAirspeed);
    }
    if !cfg.headwind_mps.is_finite() {
        return Err(GlideSlopeError::InvalidHeadwind);
    }
    Ok(())
}

/// Computes wind-adjusted glide range, required altitude, and arrival margin.
pub fn evaluate_glide_cone(
    cfg: &GlideSlopeConfig,
    altitude_m: f64,
    target_distance_m: f64,
) -> Result<GlideSlopeResult, GlideSlopeError> {
    validate_glide_config(cfg)?;
    if !altitude_m.is_finite() || altitude_m <= 0.0 {
        return Err(GlideSlopeError::InvalidAltitude);
    }
    if !target_distance_m.is_finite() || target_distance_m < 0.0 {
        return Err(GlideSlopeError::InvalidDistance);
    }

    let groundspeed = (cfg.airspeed_mps - cfg.headwind_mps).max(0.0);
    let sink_rate = cfg.airspeed_mps / cfg.ld_ratio;
    let glide_range_m = altitude_m * (groundspeed / sink_rate);

    let required_altitude_m = if target_distance_m == 0.0 {
        0.0
    } else if groundspeed <= 0.0 {
        f64::INFINITY
    } else {
        target_distance_m * sink_rate / groundspeed
    };

    let arrival_margin_m = altitude_m - required_altitude_m;
    let reachable = arrival_margin_m >= 0.0;

    Ok(GlideSlopeResult {
        glide_range_m,
        required_altitude_m,
        arrival_margin_m,
        reachable,
    })
}
