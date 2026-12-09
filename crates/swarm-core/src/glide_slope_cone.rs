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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn zero_wind_glide_range_and_margin() {
        let cfg = GlideSlopeConfig {
            ld_ratio: 10.0,
            airspeed_mps: 20.0,
            headwind_mps: 0.0,
        };
        let res = evaluate_glide_cone(&cfg, 100.0, 800.0).unwrap();
        assert!((res.glide_range_m - 1000.0).abs() < 1e-6);
        assert!((res.required_altitude_m - 80.0).abs() < 1e-6);
        assert!((res.arrival_margin_m - 20.0).abs() < 1e-6);
        assert!(res.reachable);
    }

    #[test]
    fn headwind_reduces_range_and_tailwind_extends() {
        let head = GlideSlopeConfig {
            ld_ratio: 10.0,
            airspeed_mps: 20.0,
            headwind_mps: 5.0,
        };
        let res_h = evaluate_glide_cone(&head, 100.0, 800.0).unwrap();
        assert!((res_h.glide_range_m - 750.0).abs() < 1e-6);
        assert!(!res_h.reachable);

        let tail = GlideSlopeConfig {
            headwind_mps: -5.0,
            ..head
        };
        let res_t = evaluate_glide_cone(&tail, 100.0, 800.0).unwrap();
        assert!((res_t.glide_range_m - 1250.0).abs() < 1e-6);
        assert!(res_t.reachable);
    }

    #[test]
    fn invalid_inputs_return_errors() {
        let bad_ld = GlideSlopeConfig {
            ld_ratio: 0.0,
            airspeed_mps: 20.0,
            headwind_mps: 0.0,
        };
        assert_eq!(
            evaluate_glide_cone(&bad_ld, 100.0, 500.0),
            Err(GlideSlopeError::InvalidLdRatio)
        );
        let ok = GlideSlopeConfig {
            ld_ratio: 10.0,
            airspeed_mps: 20.0,
            headwind_mps: 0.0,
        };
        assert_eq!(
            evaluate_glide_cone(&ok, f64::NAN, 500.0),
            Err(GlideSlopeError::InvalidAltitude)
        );
    }
}
