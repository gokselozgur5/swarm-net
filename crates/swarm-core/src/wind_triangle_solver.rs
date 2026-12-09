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
}

/// Normalize an angle in degrees to [0, 360).
pub fn normalize_deg(deg: f64) -> f64 {
    deg.rem_euclid(360.0)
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
    let required_heading_deg = normalize_deg(input.desired_track_deg + wca_deg);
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
