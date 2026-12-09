//! Acoustic Time-Difference-of-Arrival (TDOA) bearing and localization.

use crate::vec3::Vec3;

/// Default speed of sound in dry air at 20 C (m/s).
pub const DEFAULT_SPEED_OF_SOUND: f64 = 343.0;

/// Errors returned by acoustic localization operations.
#[derive(Debug, Clone, PartialEq)]
pub enum AcousticError {
    InsufficientMics,
    InvalidSpeedOfSound,
    SingularGeometry,
}

/// Configuration for acoustic array processing.
#[derive(Debug, Clone, Copy)]
pub struct AcousticConfig {
    pub speed_of_sound: f64,
    pub min_snr_db: f64,
}

impl Default for AcousticConfig {
    fn default() -> Self {
        Self {
            speed_of_sound: DEFAULT_SPEED_OF_SOUND,
            min_snr_db: 6.0,
        }
    }
}

/// A 3D microphone array used for TDOA bearing estimation.
#[derive(Debug, Clone)]
pub struct MicArray {
    pub positions: Vec<Vec3>,
    pub config: AcousticConfig,
}

impl MicArray {
    /// Creates a new microphone array after validating geometry and sound speed.
    pub fn new(positions: Vec<Vec3>, config: AcousticConfig) -> Result<Self, AcousticError> {
        if positions.len() < 3 {
            return Err(AcousticError::InsufficientMics);
        }
        if !config.speed_of_sound.is_finite() || config.speed_of_sound <= 0.0 {
            return Err(AcousticError::InvalidSpeedOfSound);
        }
        Ok(Self { positions, config })
    }

    /// Computes expected TDOA (seconds) between mic `i` and mic `j` for a source at `src`.
    pub fn expected_tdoa(&self, i: usize, j: usize, src: Vec3) -> f64 {
        let di = dist(self.positions[i], src);
        let dj = dist(self.positions[j], src);
        (di - dj) / self.config.speed_of_sound
    }

    /// Estimates a unit bearing vector from arrival times at each microphone.
    pub fn estimate_bearing(&self, arrival_times: &[f64]) -> Result<Vec3, AcousticError> {
        if arrival_times.len() != self.positions.len() {
            return Err(AcousticError::InsufficientMics);
        }
        if arrival_times.iter().any(|t| !t.is_finite()) {
            return Err(AcousticError::SingularGeometry);
        }
        let (mut g, mut b) = ([[0.0; 3]; 3], [0.0; 3]);
        for i in 0..self.positions.len() {
            for j in (i + 1)..self.positions.len() {
                let v = [
                    self.positions[j].x - self.positions[i].x,
                    self.positions[j].y - self.positions[i].y,
                    self.positions[j].z - self.positions[i].z,
                ];
                let y = (arrival_times[i] - arrival_times[j]) * self.config.speed_of_sound;
                for r in 0..3 {
                    b[r] += v[r] * y;
                    for k in 0..3 {
                        g[r][k] += v[r] * v[k];
                    }
                }
            }
        }
        let tr = g[0][0] + g[1][1] + g[2][2];
        if !tr.is_finite() || tr <= 1e-18 {
            return Err(AcousticError::SingularGeometry);
        }
        let u =
            solve_3x3(&g, &b, tr).map_or_else(|| solve_planar(&self.positions, &g, &b, tr), Ok)?;
        let len = (u[0] * u[0] + u[1] * u[1] + u[2] * u[2]).sqrt();
        if !len.is_finite() || len < 1e-9 {
            return Err(AcousticError::SingularGeometry);
        }
        Ok(Vec3::new(u[0] / len, u[1] / len, u[2] / len))
    }
}

fn solve_3x3(g: &[[f64; 3]; 3], b: &[f64; 3], tr: f64) -> Option<[f64; 3]> {
    let c00 = g[1][1] * g[2][2] - g[1][2] * g[2][1];
    let c01 = g[1][2] * g[2][0] - g[1][0] * g[2][2];
    let c02 = g[1][0] * g[2][1] - g[1][1] * g[2][0];
    let det = g[0][0] * c00 + g[0][1] * c01 + g[0][2] * c02;
    if det.abs() <= 1e-12 * tr.powi(3) {
        return None;
    }
    let c11 = g[0][0] * g[2][2] - g[0][2] * g[2][0];
    let c12 = g[0][1] * g[2][0] - g[0][0] * g[2][1];
    let c22 = g[0][0] * g[1][1] - g[0][1] * g[1][0];
    Some([
        (c00 * b[0] + c01 * b[1] + c02 * b[2]) / det,
        (c01 * b[0] + c11 * b[1] + c12 * b[2]) / det,
        (c02 * b[0] + c12 * b[1] + c22 * b[2]) / det,
    ])
}

fn solve_planar(
    pos: &[Vec3],
    g: &[[f64; 3]; 3],
    b: &[f64; 3],
    tr: f64,
) -> Result<[f64; 3], AcousticError> {
    let dot = |a: [f64; 3], c: [f64; 3]| a[0] * c[0] + a[1] * c[1] + a[2] * c[2];
    let mat_v = |v: [f64; 3]| [dot(g[0], v), dot(g[1], v), dot(g[2], v)];
    let p0 = pos[0];
    let e1 = pos
        .iter()
        .skip(1)
        .map(|p| [p.x - p0.x, p.y - p0.y, p.z - p0.z])
        .find_map(|v| {
            let n = dot(v, v).sqrt();
            (n > 1e-9).then_some([v[0] / n, v[1] / n, v[2] / n])
        })
        .ok_or(AcousticError::SingularGeometry)?;
    let e2 = pos
        .iter()
        .skip(1)
        .filter_map(|p| {
            let d = [p.x - p0.x, p.y - p0.y, p.z - p0.z];
            let proj = dot(d, e1);
            let w = [
                d[0] - proj * e1[0],
                d[1] - proj * e1[1],
                d[2] - proj * e1[2],
            ];
            let n = dot(w, w).sqrt();
            (n > 1e-9).then_some((n, [w[0] / n, w[1] / n, w[2] / n]))
        })
        .max_by(|a, b| a.0.total_cmp(&b.0))
        .ok_or(AcousticError::SingularGeometry)?
        .1;
    let (ge1, ge2) = (mat_v(e1), mat_v(e2));
    let (g11, g12, g22) = (dot(e1, ge1), dot(e1, ge2), dot(e2, ge2));
    let det2 = g11 * g22 - g12 * g12;
    if det2.abs() <= 1e-12 * tr * tr {
        return Err(AcousticError::SingularGeometry);
    }
    let (b1, b2) = (dot(e1, *b), dot(e2, *b));
    let (u1, u2) = ((g22 * b1 - g12 * b2) / det2, (g11 * b2 - g12 * b1) / det2);
    Ok([
        e1[0] * u1 + e2[0] * u2,
        e1[1] * u1 + e2[1] * u2,
        e1[2] * u1 + e2[2] * u2,
    ])
}

fn dist(a: Vec3, b: Vec3) -> f64 {
    ((a.x - b.x).powi(2) + (a.y - b.y).powi(2) + (a.z - b.z).powi(2)).sqrt()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_insufficient_mics_and_bad_speed() {
        let cfg = AcousticConfig::default();
        assert_eq!(
            MicArray::new(vec![Vec3::new(0.0, 0.0, 0.0)], cfg).unwrap_err(),
            AcousticError::InsufficientMics
        );
        let bad_cfg = AcousticConfig {
            speed_of_sound: -1.0,
            ..cfg
        };
        assert_eq!(
            MicArray::new(vec![Vec3::default(); 3], bad_cfg).unwrap_err(),
            AcousticError::InvalidSpeedOfSound
        );
    }

    #[test]
    fn estimates_bearing_toward_far_source() {
        let mics = vec![
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
            Vec3::new(0.0, 0.0, 1.0),
        ];
        let arr = MicArray::new(mics, AcousticConfig::default()).unwrap();
        let src = Vec3::new(100.0, 0.0, 0.0);
        let times: Vec<f64> = arr
            .positions
            .iter()
            .map(|p| dist(*p, src) / arr.config.speed_of_sound)
            .collect();
        let bearing = arr.estimate_bearing(&times).unwrap();
        assert!(bearing.x > 0.999);
        assert!(bearing.y.abs() < 0.01);
    }

    #[test]
    fn unbiased_bearing_on_asymmetric_and_planar_arrays_and_rejects_non_finite() {
        let p = |x, y, z| Vec3::new(x, y, z);
        let cfg = AcousticConfig::default();
        let arr3d = MicArray::new(
            vec![p(0., 0., 0.), p(1., 0., 0.), p(0., 1., 0.), p(0., 0., 1.)],
            cfg,
        )
        .unwrap();
        let s2 = std::f64::consts::FRAC_1_SQRT_2;
        for (src, exp) in [
            (p(1e6, 0., 0.), p(1., 0., 0.)),
            (p(7e5, 7e5, 0.), p(s2, s2, 0.)),
        ] {
            let t: Vec<f64> = arr3d
                .positions
                .iter()
                .map(|m| dist(*m, src) / 343.0)
                .collect();
            let b = arr3d.estimate_bearing(&t).unwrap();
            let err = (b.x * exp.x + b.y * exp.y + b.z * exp.z)
                .clamp(-1.0, 1.0)
                .acos()
                .to_degrees();
            assert!(err < 0.1, "err={err}");
        }
        let planar = MicArray::new(vec![p(0., 0., 0.), p(1., 0., 0.), p(0., 1., 0.)], cfg).unwrap();
        let tp: Vec<f64> = planar
            .positions
            .iter()
            .map(|m| dist(*m, p(1e6, 0., 0.)) / 343.0)
            .collect();
        let bp = planar.estimate_bearing(&tp).unwrap();
        assert!(bp.x.clamp(-1.0, 1.0).acos().to_degrees() < 0.1);
        assert!(arr3d.estimate_bearing(&[f64::NAN, 0.0, 0.0, 0.0]).is_err());
        assert!(arr3d
            .estimate_bearing(&[f64::INFINITY, 0.0, 0.0, 0.0])
            .is_err());
    }
}
