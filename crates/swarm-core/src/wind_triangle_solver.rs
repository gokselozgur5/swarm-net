//! 2D aviation wind-triangle solver for WCA, required heading, and groundspeed.

/// Input parameters for the 2D aviation wind-triangle solver.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WindTriangleInput {
    /// True airspeed (m/s or knots, must be finite and > 0).
    pub tas: f64,
    /// Desired ground track in degrees [0, 360).
    pub desired_track_deg: f64,
    /// Wind-from direction in degrees [0, 360) (meteorological convention).
    pub wind_from_deg: f64,
    /// Wind speed in same units as TAS (must be finite and >= 0).
    pub wind_speed: f64,
}

/// Output of the 2D aviation wind-triangle solver.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WindTriangleSolution {
    /// Wind-correction angle in degrees (-90, 90); positive = crab right.
    pub wca_deg: f64,
    /// Required true heading in degrees [0, 360).
    pub required_heading_deg: f64,
    /// Groundspeed in same units as TAS (> 0).
    pub groundspeed: f64,
}

/// Validation and solvability errors for the wind-triangle solver.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WindTriangleError {
    /// One or more inputs are NaN or infinite.
    NonFiniteInput,
    /// TAS must be strictly positive.
    NonPositiveTas,
    /// Wind speed must be non-negative.
    NegativeWindSpeed,
    /// Crosswind component exceeds TAS, or headwind prevents positive groundspeed.
    UnachievableTrack,
    /// Angle in degrees is NaN or infinite.
    NonFiniteAngle,
}

/// Normalize an angle in degrees to [0, 360).
pub fn normalize_deg(deg: f64) -> Result<f64, WindTriangleError> {
    if !deg.is_finite() {
        return Err(WindTriangleError::NonFiniteAngle);
    }
    let wrapped = deg.rem_euclid(360.0);
    if wrapped == 360.0 {
        Ok(0.0)
    } else {
        Ok(wrapped)
    }
}

/// Validate inputs and return crosswind-to-TAS ratio `sin(wca)` if valid.
pub(crate) fn validate_and_crosswind_ratio(
    input: &WindTriangleInput,
) -> Result<f64, WindTriangleError> {
    let vals = [
        input.tas,
        input.desired_track_deg,
        input.wind_from_deg,
        input.wind_speed,
    ];
    if vals.iter().any(|v| !v.is_finite()) {
        return Err(WindTriangleError::NonFiniteInput);
    }
    if input.tas <= 0.0 {
        return Err(WindTriangleError::NonPositiveTas);
    }
    if input.wind_speed < 0.0 {
        return Err(WindTriangleError::NegativeWindSpeed);
    }
    let wind_angle_rad = (input.wind_from_deg - input.desired_track_deg).to_radians();
    let ratio = (input.wind_speed / input.tas) * wind_angle_rad.sin();
    if ratio.abs() >= 1.0 {
        return Err(WindTriangleError::UnachievableTrack);
    }
    Ok(ratio)
}

/// Solve the 2D aviation wind triangle for WCA, required heading, and groundspeed.
pub fn solve_wind_triangle(
    input: &WindTriangleInput,
) -> Result<WindTriangleSolution, WindTriangleError> {
    let sin_wca = validate_and_crosswind_ratio(input)?;
    let wca_rad = sin_wca.asin();
    let wca_deg = wca_rad.to_degrees();
    let required_heading_deg = normalize_deg(input.desired_track_deg + wca_deg)?;
    let wind_angle_rad = (input.wind_from_deg - input.desired_track_deg).to_radians();
    let groundspeed = input.tas * wca_rad.cos() - input.wind_speed * wind_angle_rad.cos();
    if groundspeed <= 0.0 {
        return Err(WindTriangleError::UnachievableTrack);
    }
    Ok(WindTriangleSolution {
        wca_deg,
        required_heading_deg,
        groundspeed,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn approx_eq(a: f64, b: f64, eps: f64) -> bool {
        (a - b).abs() < eps
    }

    #[test]
    fn calm_wind_and_head_tailwind() {
        let calm = solve_wind_triangle(&WindTriangleInput {
            tas: 100.0,
            desired_track_deg: 45.0,
            wind_from_deg: 0.0,
            wind_speed: 0.0,
        })
        .unwrap();
        assert!(approx_eq(calm.wca_deg, 0.0, 1e-9));
        assert!(approx_eq(calm.required_heading_deg, 45.0, 1e-9));
        assert!(approx_eq(calm.groundspeed, 100.0, 1e-9));

        let head = solve_wind_triangle(&WindTriangleInput {
            tas: 100.0,
            desired_track_deg: 90.0,
            wind_from_deg: 90.0,
            wind_speed: 20.0,
        })
        .unwrap();
        assert!(approx_eq(head.groundspeed, 80.0, 1e-9));
    }

    #[test]
    fn crosswind_crab_and_wrap() {
        let sol = solve_wind_triangle(&WindTriangleInput {
            tas: 100.0,
            desired_track_deg: 0.0,
            wind_from_deg: 270.0,
            wind_speed: 50.0,
        })
        .unwrap();
        assert!(approx_eq(sol.wca_deg, -30.0, 1e-6));
        assert!(approx_eq(sol.required_heading_deg, 330.0, 1e-6));
        assert!(approx_eq(
            sol.groundspeed,
            100.0 * 30.0_f64.to_radians().cos(),
            1e-6
        ));
    }

    #[test]
    fn normalize_deg_maps_full_circle_and_tiny_negatives_to_zero() {
        for deg in [-1e-15_f64, -1e-16, -2.8e-14, 360.0, -360.0] {
            assert_eq!(normalize_deg(deg), Ok(0.0));
        }
    }

    #[test]
    fn normalize_deg_rejects_non_finite() {
        assert_eq!(
            normalize_deg(f64::NAN),
            Err(WindTriangleError::NonFiniteAngle)
        );
        assert_eq!(
            normalize_deg(f64::INFINITY),
            Err(WindTriangleError::NonFiniteAngle)
        );
    }

    #[test]
    fn rejects_invalid_and_unachievable_inputs() {
        assert_eq!(
            solve_wind_triangle(&WindTriangleInput {
                tas: f64::NAN,
                desired_track_deg: 0.0,
                wind_from_deg: 0.0,
                wind_speed: 0.0,
            }),
            Err(WindTriangleError::NonFiniteInput)
        );
        assert_eq!(
            solve_wind_triangle(&WindTriangleInput {
                tas: 0.0,
                desired_track_deg: 0.0,
                wind_from_deg: 0.0,
                wind_speed: 0.0,
            }),
            Err(WindTriangleError::NonPositiveTas)
        );
        assert_eq!(
            solve_wind_triangle(&WindTriangleInput {
                tas: 50.0,
                desired_track_deg: 0.0,
                wind_from_deg: 90.0,
                wind_speed: 50.0,
            }),
            Err(WindTriangleError::UnachievableTrack)
        );
    }
}
