//! Declarative mission DSL parser and validator for swarm-net.
//!
//! Implements the Rust per-vehicle flight-plan grammar (spec #288), which is
//! distinct from the Python swarm-planning grammar in `swarm_net/mission_dsl.py`
//! (spec #286). See `docs/MISSION_DSL.md` for the full grammar comparison.

use std::fmt;

/// A single parsed mission command.
#[derive(Debug, Clone, PartialEq)]
pub enum MissionStep {
    /// Ascend to target altitude in meters.
    Takeoff { altitude_m: f64 },
    /// Fly to local NED/ENU coordinates at a given speed.
    Waypoint {
        x: f64,
        y: f64,
        z: f64,
        speed_mps: f64,
    },
    /// Hold position for a duration in seconds.
    Hover { duration_s: f64 },
    /// Descend and land at current position.
    Land,
    /// Return to launch coordinates.
    Rtl,
}

/// Errors produced during DSL parsing or validation.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum DslError {
    /// Line number (1-based) and reason for parse failure.
    ParseError { line: usize, message: String },
    /// Semantic validation failure across mission steps.
    ValidationError(String),
}

impl fmt::Display for DslError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::ParseError { line, message } => write!(f, "line {line}: {message}"),
            Self::ValidationError(msg) => write!(f, "validation error: {msg}"),
        }
    }
}

impl std::error::Error for DslError {}

fn parse_f64(token: Option<&str>, name: &str, line: usize) -> Result<f64, DslError> {
    let raw = token.ok_or_else(|| DslError::ParseError {
        line,
        message: format!("missing {name}"),
    })?;
    let val = raw.parse::<f64>().map_err(|_| DslError::ParseError {
        line,
        message: format!("invalid {name}: '{raw}'"),
    })?;
    if !val.is_finite() {
        return Err(DslError::ParseError {
            line,
            message: format!("non-finite {name}: '{raw}'"),
        });
    }
    Ok(val)
}

/// Parse a multi-line mission DSL script into typed steps.
pub fn parse_mission(script: &str) -> Result<Vec<MissionStep>, DslError> {
    let mut steps = Vec::new();
    for (idx, raw_line) in script.lines().enumerate() {
        let line_no = idx + 1;
        let trimmed = raw_line.split('#').next().unwrap_or("").trim();
        if trimmed.is_empty() {
            continue;
        }
        let mut parts = trimmed.split_whitespace();
        let cmd = parts.next().unwrap_or("");
        let step = match cmd.to_ascii_uppercase().as_str() {
            "TAKEOFF" => MissionStep::Takeoff {
                altitude_m: parse_f64(parts.next(), "altitude_m", line_no)?,
            },
            "WAYPOINT" => MissionStep::Waypoint {
                x: parse_f64(parts.next(), "x", line_no)?,
                y: parse_f64(parts.next(), "y", line_no)?,
                z: parse_f64(parts.next(), "z", line_no)?,
                speed_mps: parse_f64(parts.next(), "speed_mps", line_no)?,
            },
            "HOVER" => MissionStep::Hover {
                duration_s: parse_f64(parts.next(), "duration_s", line_no)?,
            },
            "LAND" => MissionStep::Land,
            "RTL" => MissionStep::Rtl,
            other => {
                return Err(DslError::ParseError {
                    line: line_no,
                    message: format!("unknown command '{other}'"),
                });
            }
        };
        if let Some(extra) = parts.next() {
            return Err(DslError::ParseError {
                line: line_no,
                message: format!("unexpected trailing token '{extra}'"),
            });
        }
        steps.push(step);
    }
    Ok(steps)
}

/// Validate semantic constraints on a parsed mission plan.
pub fn validate_mission(steps: &[MissionStep]) -> Result<(), DslError> {
    if steps.is_empty() {
        return Err(DslError::ValidationError("mission has no steps".into()));
    }
    if !matches!(steps.first(), Some(MissionStep::Takeoff { .. })) {
        return Err(DslError::ValidationError(
            "mission must start with TAKEOFF".into(),
        ));
    }
    if !matches!(steps.last(), Some(MissionStep::Land | MissionStep::Rtl)) {
        return Err(DslError::ValidationError(
            "mission must end with LAND or RTL".into(),
        ));
    }
    for step in steps {
        match step {
            MissionStep::Takeoff { altitude_m }
                if !altitude_m.is_finite() || !(*altitude_m > 0.0) =>
            {
                return Err(DslError::ValidationError(
                    "takeoff altitude must be finite and positive".into(),
                ));
            }
            MissionStep::Waypoint { x, y, z, .. }
                if !x.is_finite() || !y.is_finite() || !z.is_finite() =>
            {
                return Err(DslError::ValidationError(
                    "waypoint coordinates must be finite".into(),
                ));
            }
            MissionStep::Waypoint { speed_mps, .. }
                if !speed_mps.is_finite() || !(*speed_mps > 0.0) =>
            {
                return Err(DslError::ValidationError(
                    "waypoint speed must be finite and positive".into(),
                ));
            }
            MissionStep::Hover { duration_s }
                if !duration_s.is_finite() || !(*duration_s > 0.0) =>
            {
                return Err(DslError::ValidationError(
                    "hover duration must be finite and positive".into(),
                ));
            }
            _ => {}
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parse_and_validate_valid_mission() {
        let script = "# patrol\nTAKEOFF 15.0\nWAYPOINT 10.0 20.0 15.0 5.0\nHOVER 3.0\nRTL\n";
        let steps = parse_mission(script).expect("should parse");
        assert_eq!(steps.len(), 4);
        assert!(validate_mission(&steps).is_ok());
    }

    #[test]
    fn parse_rejects_unknown_command() {
        let err = parse_mission("ORBIT 10 5").unwrap_err();
        assert!(matches!(err, DslError::ParseError { line: 1, .. }));
    }

    #[test]
    fn validate_rejects_missing_takeoff_or_land() {
        let steps = parse_mission("WAYPOINT 1 2 3 4\nLAND").unwrap();
        assert!(validate_mission(&steps).is_err());

        let steps = parse_mission("TAKEOFF 10\nHOVER 2").unwrap();
        assert!(validate_mission(&steps).is_err());
    }

    #[test]
    fn validate_rejects_non_positive_params() {
        let steps = parse_mission("TAKEOFF 0\nLAND").unwrap();
        assert!(validate_mission(&steps).is_err());
    }

    #[test]
    fn rejects_non_finite_mission_parameters() {
        for script in [
            "TAKEOFF nan\nLAND",
            "TAKEOFF 1e400\nLAND",
            "TAKEOFF 10\nWAYPOINT 1 2 3 nan\nRTL",
            "TAKEOFF 10\nWAYPOINT inf 0 0 5\nLAND",
            "TAKEOFF 10\nHOVER inf\nLAND",
        ] {
            let parsed = parse_mission(script);
            assert!(
                parsed.is_err() || validate_mission(&parsed.unwrap()).is_err(),
                "expected error for script: {script}"
            );
        }

        let cases = [
            vec![
                MissionStep::Takeoff {
                    altitude_m: f64::NAN,
                },
                MissionStep::Land,
            ],
            vec![
                MissionStep::Takeoff {
                    altitude_m: f64::INFINITY,
                },
                MissionStep::Land,
            ],
            vec![
                MissionStep::Takeoff { altitude_m: 10.0 },
                MissionStep::Waypoint {
                    x: f64::NAN,
                    y: 0.0,
                    z: 0.0,
                    speed_mps: 5.0,
                },
                MissionStep::Land,
            ],
            vec![
                MissionStep::Takeoff { altitude_m: 10.0 },
                MissionStep::Waypoint {
                    x: 0.0,
                    y: f64::INFINITY,
                    z: 0.0,
                    speed_mps: 5.0,
                },
                MissionStep::Land,
            ],
            vec![
                MissionStep::Takeoff { altitude_m: 10.0 },
                MissionStep::Waypoint {
                    x: 0.0,
                    y: 0.0,
                    z: f64::NEG_INFINITY,
                    speed_mps: 5.0,
                },
                MissionStep::Land,
            ],
            vec![
                MissionStep::Takeoff { altitude_m: 10.0 },
                MissionStep::Waypoint {
                    x: 1.0,
                    y: 2.0,
                    z: 3.0,
                    speed_mps: f64::NAN,
                },
                MissionStep::Rtl,
            ],
            vec![
                MissionStep::Takeoff { altitude_m: 10.0 },
                MissionStep::Hover {
                    duration_s: f64::INFINITY,
                },
                MissionStep::Land,
            ],
        ];
        for steps in cases {
            assert!(validate_mission(&steps).is_err());
        }
    }

    #[test]
    fn parse_rejects_trailing_tokens() {
        for script in [
            "TAKEOFF 10.0 20.0",
            "WAYPOINT 1 2 3 4 5",
            "HOVER 3.0 extra",
            "LAND foo",
            "RTL bar",
        ] {
            let err = parse_mission(script).unwrap_err();
            assert!(matches!(err, DslError::ParseError { line: 1, .. }));
        }
    }
}
