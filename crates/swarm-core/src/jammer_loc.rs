//! RF jammer localization from distributed RSSI/SNR sensor observations.

use crate::vec3::Vec3;

/// Errors returned by jammer localization routines.
#[derive(Debug, Clone, PartialEq)]
pub enum JammerLocError {
    /// Fewer than three valid observations were provided.
    InsufficientObservations,
    /// Path-loss exponent or reference parameters are invalid.
    InvalidModelParams,
    /// Observations are geometrically degenerate or weights sum to zero.
    DegenerateGeometry,
    /// A sensor position component or SNR value is non-finite.
    NonFiniteInput,
}

/// A single sensor observation of a suspected jammer.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SensorObservation {
    pub sensor_pos: Vec3,
    pub rssi_dbm: f64,
    pub snr_db: f64,
}

/// Estimated 3D position and uncertainty of the jammer.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct JammerEstimate {
    pub position: Vec3,
    pub uncertainty_m: f64,
    pub confidence: f64,
}

/// Estimate distance in meters from RSSI using a log-distance path-loss model.
pub fn estimate_distance_m(
    rssi_dbm: f64,
    tx_power_1m_dbm: f64,
    path_loss_exp: f64,
) -> Result<f64, JammerLocError> {
    if !rssi_dbm.is_finite()
        || !tx_power_1m_dbm.is_finite()
        || !path_loss_exp.is_finite()
        || path_loss_exp <= 0.0
    {
        return Err(JammerLocError::InvalidModelParams);
    }
    let exp = (tx_power_1m_dbm - rssi_dbm) / (10.0 * path_loss_exp);
    let dist = 10.0_f64.powf(exp).max(0.1);
    if !dist.is_finite() {
        return Err(JammerLocError::InvalidModelParams);
    }
    Ok(dist)
}

/// Localize a jammer using weighted linear least-squares trilateration with centroid fallback.
pub fn localize_jammer(
    observations: &[SensorObservation],
    tx_power_1m_dbm: f64,
    path_loss_exp: f64,
) -> Result<JammerEstimate, JammerLocError> {
    if observations.len() < 3 {
        return Err(JammerLocError::InsufficientObservations);
    }
    let mut sum_w = 0.0;
    let mut rows = Vec::with_capacity(observations.len());
    for obs in observations {
        if !obs.sensor_pos.x.is_finite()
            || !obs.sensor_pos.y.is_finite()
            || !obs.sensor_pos.z.is_finite()
            || !obs.snr_db.is_finite()
        {
            return Err(JammerLocError::NonFiniteInput);
        }
        let d = estimate_distance_m(obs.rssi_dbm, tx_power_1m_dbm, path_loss_exp)?;
        let snr_factor = (obs.snr_db.max(0.0) + 1.0).min(30.0);
        let w = snr_factor / (d * d);
        let (x, y, z) = (obs.sensor_pos.x, obs.sensor_pos.y, obs.sensor_pos.z);
        sum_w += w;
        rows.push((x, y, z, d, x * x + y * y - d * d, w));
    }
    if sum_w <= 0.0 || !sum_w.is_finite() {
        return Err(JammerLocError::DegenerateGeometry);
    }
    let inv = 1.0 / sum_w;
    let mean_x = rows.iter().map(|r| r.5 * r.0).sum::<f64>() * inv;
    let mean_y = rows.iter().map(|r| r.5 * r.1).sum::<f64>() * inv;
    let mean_z = rows.iter().map(|r| r.5 * r.2).sum::<f64>() * inv;
    let mean_c = rows.iter().map(|r| r.5 * r.4).sum::<f64>() * inv;
    let (mut a11, mut a12, mut a22, mut b1, mut b2) = (0.0, 0.0, 0.0, 0.0, 0.0);
    for &(x, y, _, _, c, w) in &rows {
        let (ax, ay, rhs) = (2.0 * (x - mean_x), 2.0 * (y - mean_y), c - mean_c);
        a11 += w * ax * ax;
        a12 += w * ax * ay;
        a22 += w * ay * ay;
        b1 += w * ax * rhs;
        b2 += w * ay * rhs;
    }
    let det = a11 * a22 - a12 * a12;
    let position = if det.abs() >= 1e-9 {
        Vec3::new(
            (a22 * b1 - a12 * b2) / det,
            (a11 * b2 - a12 * b1) / det,
            mean_z,
        )
    } else {
        Vec3::new(mean_x, mean_y, mean_z)
    };
    if !position.x.is_finite() || !position.y.is_finite() || !position.z.is_finite() {
        return Err(JammerLocError::DegenerateGeometry);
    }
    let res_sq: f64 = rows
        .iter()
        .map(|&(x, y, z, d, _, w)| {
            let est_d =
                ((x - position.x).powi(2) + (y - position.y).powi(2) + (z - position.z).powi(2))
                    .sqrt();
            w * (est_d - d).powi(2)
        })
        .sum();
    let confidence = (observations.len() as f64 / 6.0).clamp(0.1, 1.0);
    Ok(JammerEstimate {
        position,
        uncertainty_m: (res_sq * inv).sqrt(),
        confidence,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_estimate_distance_nominal() {
        let d = estimate_distance_m(-40.0, -40.0, 2.0).unwrap();
        assert!((d - 1.0).abs() < 1e-6);
    }

    #[test]
    fn test_estimate_distance_invalid_params() {
        assert_eq!(
            estimate_distance_m(-50.0, -40.0, 0.0),
            Err(JammerLocError::InvalidModelParams)
        );
    }

    #[test]
    fn test_localize_jammer_insufficient() {
        let obs = [SensorObservation {
            sensor_pos: Vec3::new(0.0, 0.0, 0.0),
            rssi_dbm: -50.0,
            snr_db: 10.0,
        }];
        assert_eq!(
            localize_jammer(&obs, -40.0, 2.0),
            Err(JammerLocError::InsufficientObservations)
        );
    }

    #[test]
    fn test_localize_jammer_centroid() {
        let obs = [
            SensorObservation {
                sensor_pos: Vec3::new(10.0, 0.0, 0.0),
                rssi_dbm: -50.0,
                snr_db: 15.0,
            },
            SensorObservation {
                sensor_pos: Vec3::new(-10.0, 0.0, 0.0),
                rssi_dbm: -50.0,
                snr_db: 15.0,
            },
            SensorObservation {
                sensor_pos: Vec3::new(0.0, 10.0, 0.0),
                rssi_dbm: -50.0,
                snr_db: 15.0,
            },
            SensorObservation {
                sensor_pos: Vec3::new(0.0, -10.0, 0.0),
                rssi_dbm: -50.0,
                snr_db: 15.0,
            },
        ];
        let est = localize_jammer(&obs, -40.0, 2.0).unwrap();
        assert!(est.position.x.abs() < 1e-6);
        assert!(est.position.y.abs() < 1e-6);
        assert!(est.confidence > 0.5);
    }

    #[test]
    fn test_localize_jammer_rejects_non_finite_inputs() {
        let base = SensorObservation {
            sensor_pos: Vec3::new(0.0, 0.0, 0.0),
            rssi_dbm: -50.0,
            snr_db: 10.0,
        };
        let second = SensorObservation {
            sensor_pos: Vec3::new(10.0, 0.0, 0.0),
            ..base
        };
        let nan_pos = [
            base,
            second,
            SensorObservation {
                sensor_pos: Vec3::new(f64::NAN, 0.0, 0.0),
                ..base
            },
        ];
        assert_eq!(
            localize_jammer(&nan_pos, -40.0, 2.0),
            Err(JammerLocError::NonFiniteInput)
        );

        let inf_pos = [
            base,
            second,
            SensorObservation {
                sensor_pos: Vec3::new(f64::INFINITY, 0.0, 0.0),
                ..base
            },
        ];
        assert_eq!(
            localize_jammer(&inf_pos, -40.0, 2.0),
            Err(JammerLocError::NonFiniteInput)
        );

        let nan_snr = [
            base,
            second,
            SensorObservation {
                sensor_pos: Vec3::new(0.0, 10.0, 0.0),
                snr_db: f64::NAN,
                ..base
            },
        ];
        assert_eq!(
            localize_jammer(&nan_snr, -40.0, 2.0),
            Err(JammerLocError::NonFiniteInput)
        );
    }

    #[test]
    fn test_localize_jammer_outside_sensor_hull() {
        let tx = -40.0;
        let n = 2.0;
        let jammer = Vec3::new(50.0, 0.0, 0.0);
        let sensors = [
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(10.0, 0.0, 0.0),
            Vec3::new(0.0, 10.0, 0.0),
        ];
        let obs: Vec<SensorObservation> = sensors
            .iter()
            .map(|&s| {
                let d = ((s.x - jammer.x).powi(2) + (s.y - jammer.y).powi(2)).sqrt();
                SensorObservation {
                    sensor_pos: s,
                    rssi_dbm: tx - 10.0 * n * d.log10(),
                    snr_db: 20.0,
                }
            })
            .collect();
        let est = localize_jammer(&obs, tx, n).unwrap();
        assert!((est.position.x - 50.0).abs() < 1e-2, "x={}", est.position.x);
        assert!(est.position.y.abs() < 1e-2, "y={}", est.position.y);
        assert!(est.uncertainty_m < 1.0, "unc={}", est.uncertainty_m);
    }

    #[test]
    fn test_estimate_distance_overflow_returns_err() {
        assert_eq!(
            estimate_distance_m(-10_000.0, 0.0, 0.001),
            Err(JammerLocError::InvalidModelParams)
        );
    }
}
