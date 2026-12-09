//! TDOA acoustic emergency beacon localizer for 2D and 3D swarm arrays.

use crate::vec3::Vec3;

/// Default speed of sound in dry air at 20 C (m/s).
pub const DEFAULT_SPEED_OF_SOUND_MPS: f64 = 343.0;

/// Errors returned by acoustic emergency beacon localization.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AcousticBeaconError {
    InvalidConfig,
    InsufficientReceivers,
    InvalidMeasurement,
    SingularGeometry,
    DidNotConverge,
}

/// Spatial dimensionality used by the iterative TDOA solver.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SolverMode {
    Plan2D,
    Spatial3D,
}

/// Configuration for the damped Gauss-Newton TDOA localizer.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BeaconSolverConfig {
    pub speed_of_sound_mps: f64,
    pub mode: SolverMode,
    pub max_iterations: usize,
    pub convergence_tol_m: f64,
    pub damping: f64,
    pub residual_scale_m: f64,
}

impl Default for BeaconSolverConfig {
    fn default() -> Self {
        Self {
            speed_of_sound_mps: DEFAULT_SPEED_OF_SOUND_MPS,
            mode: SolverMode::Spatial3D,
            max_iterations: 40,
            convergence_tol_m: 1e-4,
            damping: 1e-3,
            residual_scale_m: 1.5,
        }
    }
}

impl BeaconSolverConfig {
    /// Validates speed of sound, iteration cap, and damping bounds.
    pub fn validate(&self) -> Result<(), AcousticBeaconError> {
        let pos = [
            self.speed_of_sound_mps,
            self.convergence_tol_m,
            self.residual_scale_m,
        ];
        if self.max_iterations == 0
            || !self.damping.is_finite()
            || self.damping < 0.0
            || pos.iter().any(|v| !v.is_finite() || *v <= 0.0)
        {
            return Err(AcousticBeaconError::InvalidConfig);
        }
        Ok(())
    }
}

/// Acoustic arrival observation recorded at a receiver node.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ReceiverObservation {
    pub receiver_id: u32,
    pub position: Vec3,
    pub arrival_time_s: f64,
    pub snr_db: f64,
}

/// Localized acoustic emergency beacon position and quality metrics.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BeaconEstimate {
    pub position: Vec3,
    pub rms_residual_m: f64,
    pub confidence: f64,
    pub iterations: usize,
    pub converged: bool,
}

/// Computes speed of sound (m/s) from ambient air temperature in Celsius.
pub fn speed_of_sound_from_temp_c(temp_c: f64) -> Result<f64, AcousticBeaconError> {
    if !temp_c.is_finite() || !(-80.0..=80.0).contains(&temp_c) {
        return Err(AcousticBeaconError::InvalidConfig);
    }
    Ok(331.3 * (1.0 + temp_c / 273.15).sqrt())
}

/// Converts arrival time difference `(arrival_i_s - arrival_j_s)` to range difference (m).
pub fn tdoa_range_difference_m(
    arrival_i_s: f64,
    arrival_j_s: f64,
    speed_of_sound_mps: f64,
) -> Result<f64, AcousticBeaconError> {
    if !arrival_i_s.is_finite() || !arrival_j_s.is_finite() {
        return Err(AcousticBeaconError::InvalidMeasurement);
    }
    if !speed_of_sound_mps.is_finite() || speed_of_sound_mps <= 0.0 {
        return Err(AcousticBeaconError::InvalidConfig);
    }
    Ok((arrival_i_s - arrival_j_s) * speed_of_sound_mps)
}

/// Computes Euclidean range difference `||source - receiver_i|| - ||source - receiver_ref||`.
pub fn expected_range_difference_m(source: Vec3, receiver_i: Vec3, receiver_ref: Vec3) -> f64 {
    source.sub(receiver_i).norm() - source.sub(receiver_ref).norm()
}

/// Computes normalized localization confidence in `[0.0, 1.0]` from RMS residual and array size.
pub fn compute_residual_confidence(
    rms_residual_m: f64,
    receiver_count: usize,
    min_required: usize,
    converged: bool,
    residual_scale_m: f64,
) -> f64 {
    if !rms_residual_m.is_finite() || !residual_scale_m.is_finite() || residual_scale_m <= 0.0 {
        return 0.0;
    }
    let res_score = (-rms_residual_m.max(0.0) / residual_scale_m).exp();
    let geom_factor = (receiver_count as f64 / (min_required + 1).max(1) as f64).clamp(0.4, 1.0);
    let conv_factor = if converged { 1.0 } else { 0.5 };
    (res_score * geom_factor * conv_factor).clamp(0.0, 1.0)
}

fn solve_linear_2x2(a: [[f64; 2]; 2], b: [f64; 2]) -> Result<[f64; 2], AcousticBeaconError> {
    let det = a[0][0] * a[1][1] - a[0][1] * a[1][0];
    if !det.is_finite() || det.abs() < 1e-12 {
        return Err(AcousticBeaconError::SingularGeometry);
    }
    Ok([
        (b[0] * a[1][1] - a[0][1] * b[1]) / det,
        (a[0][0] * b[1] - b[0] * a[1][0]) / det,
    ])
}

fn solve_linear_3x3(a: [[f64; 3]; 3], b: [f64; 3]) -> Result<[f64; 3], AcousticBeaconError> {
    let c00 = a[1][1] * a[2][2] - a[1][2] * a[2][1];
    let c01 = a[1][2] * a[2][0] - a[1][0] * a[2][2];
    let c02 = a[1][0] * a[2][1] - a[1][1] * a[2][0];
    let det = a[0][0] * c00 + a[0][1] * c01 + a[0][2] * c02;
    if !det.is_finite() || det.abs() < 1e-12 {
        return Err(AcousticBeaconError::SingularGeometry);
    }
    let c10 = a[0][2] * a[2][1] - a[0][1] * a[2][2];
    let c11 = a[0][0] * a[2][2] - a[0][2] * a[2][0];
    let c12 = a[0][1] * a[2][0] - a[0][0] * a[2][1];
    let c20 = a[0][1] * a[1][2] - a[0][2] * a[1][1];
    let c21 = a[0][2] * a[1][0] - a[0][0] * a[1][2];
    let c22 = a[0][0] * a[1][1] - a[0][1] * a[1][0];
    let inv = 1.0 / det;
    Ok([
        (b[0] * c00 + b[1] * c10 + b[2] * c20) * inv,
        (b[0] * c01 + b[1] * c11 + b[2] * c21) * inv,
        (b[0] * c02 + b[1] * c12 + b[2] * c22) * inv,
    ])
}

fn is_finite_vec3(v: Vec3) -> bool {
    v.x.is_finite() && v.y.is_finite() && v.z.is_finite()
}

fn validate_observations(
    observations: &[ReceiverObservation],
    min_required: usize,
) -> Result<usize, AcousticBeaconError> {
    if observations.len() < min_required {
        return Err(AcousticBeaconError::InsufficientReceivers);
    }
    let mut best_idx = 0;
    for (idx, obs) in observations.iter().enumerate() {
        if !is_finite_vec3(obs.position)
            || !obs.arrival_time_s.is_finite()
            || !obs.snr_db.is_finite()
        {
            return Err(AcousticBeaconError::InvalidMeasurement);
        }
        let best = &observations[best_idx];
        if obs.arrival_time_s < best.arrival_time_s
            || (obs.arrival_time_s == best.arrival_time_s && obs.snr_db > best.snr_db)
        {
            best_idx = idx;
        }
    }
    Ok(best_idx)
}

fn initial_position(
    observations: &[ReceiverObservation],
    guess: Option<Vec3>,
) -> Result<Vec3, AcousticBeaconError> {
    if let Some(g) = guess {
        if !is_finite_vec3(g) {
            return Err(AcousticBeaconError::InvalidMeasurement);
        }
        return Ok(g);
    }
    let n = observations.len() as f64;
    let sum = observations
        .iter()
        .fold(Vec3::default(), |acc, o| acc.add(o.position));
    Ok(sum.scale(1.0 / n))
}

fn unit_ray(pos: Vec3, rx: Vec3) -> (f64, Vec3) {
    let diff = pos.sub(rx);
    let d = diff.norm();
    if d < 1e-9 {
        (0.0, Vec3::default())
    } else {
        (d, diff.scale(1.0 / d))
    }
}

fn compute_rms_residual(
    pos: Vec3,
    observations: &[ReceiverObservation],
    ref_idx: usize,
    speed: f64,
) -> f64 {
    let ref_obs = observations[ref_idx];
    let mut sum_sq = 0.0;
    let mut count = 0usize;
    for (idx, obs) in observations.iter().enumerate() {
        if idx == ref_idx {
            continue;
        }
        let meas_diff = (obs.arrival_time_s - ref_obs.arrival_time_s) * speed;
        let pred_diff = expected_range_difference_m(pos, obs.position, ref_obs.position);
        let r = pred_diff - meas_diff;
        sum_sq += r * r;
        count += 1;
    }
    if count == 0 {
        0.0
    } else {
        (sum_sq / count as f64).sqrt()
    }
}

fn accumulate_normal_system(
    pos: Vec3,
    observations: &[ReceiverObservation],
    ref_idx: usize,
    speed: f64,
) -> ([[f64; 3]; 3], [f64; 3]) {
    let ref_obs = observations[ref_idx];
    let (d_ref, u_ref) = unit_ray(pos, ref_obs.position);
    let mut mat = [[0.0; 3]; 3];
    let mut rhs = [0.0; 3];
    for (idx, obs) in observations.iter().enumerate() {
        if idx == ref_idx {
            continue;
        }
        let (d_i, u_i) = unit_ray(pos, obs.position);
        let r = (d_i - d_ref) - (obs.arrival_time_s - ref_obs.arrival_time_s) * speed;
        let j = [u_i.x - u_ref.x, u_i.y - u_ref.y, u_i.z - u_ref.z];
        let w = ((obs.snr_db.max(0.0) + 1.0) / 10.0).clamp(0.1, 4.0);
        for row in 0..3 {
            rhs[row] -= w * j[row] * r;
            for col in 0..3 {
                mat[row][col] += w * j[row] * j[col];
            }
        }
    }
    (mat, rhs)
}

fn solve_normal_step(
    mat: [[f64; 3]; 3],
    rhs: [f64; 3],
    mode: SolverMode,
    damping: f64,
) -> Result<Vec3, AcousticBeaconError> {
    match mode {
        SolverMode::Plan2D => {
            let raw = [[mat[0][0], mat[0][1]], [mat[1][0], mat[1][1]]];
            let _ = solve_linear_2x2(raw, [rhs[0], rhs[1]])?;
            let damped = [
                [mat[0][0] + damping, mat[0][1]],
                [mat[1][0], mat[1][1] + damping],
            ];
            let d = solve_linear_2x2(damped, [rhs[0], rhs[1]])?;
            Ok(Vec3::new(d[0], d[1], 0.0))
        }
        SolverMode::Spatial3D => {
            let _ = solve_linear_3x3(mat, rhs)?;
            let mut damped = mat;
            for (i, row) in damped.iter_mut().enumerate() {
                row[i] += damping;
            }
            let d = solve_linear_3x3(damped, rhs)?;
            Ok(Vec3::new(d[0], d[1], d[2]))
        }
    }
}

fn run_lm_seed(
    mut pos: Vec3,
    observations: &[ReceiverObservation],
    ref_idx: usize,
    config: &BeaconSolverConfig,
) -> Result<(Vec3, f64, usize, bool), AcousticBeaconError> {
    let mut rms = compute_rms_residual(pos, observations, ref_idx, config.speed_of_sound_mps);
    let mut lambda = config.damping;
    let mut iterations = 0usize;
    let mut converged = false;
    for iter in 1..=config.max_iterations {
        iterations = iter;
        let (mat, rhs) =
            accumulate_normal_system(pos, observations, ref_idx, config.speed_of_sound_mps);
        let delta = solve_normal_step(mat, rhs, config.mode, lambda)?.clamp_norm(50.0);
        let cand = pos.add(delta);
        let cand_rms = compute_rms_residual(cand, observations, ref_idx, config.speed_of_sound_mps);
        if cand_rms < rms {
            pos = cand;
            rms = cand_rms;
            lambda = (lambda * 0.5).max(config.damping);
        } else {
            lambda = (lambda * 10.0).max(1e-3).min(1e9);
        }
        if delta.norm() <= config.convergence_tol_m {
            converged = true;
            break;
        }
    }
    Ok((pos, rms, iterations, converged))
}

/// Localizes an acoustic emergency beacon using multi-seed Levenberg-Marquardt TDOA.
pub fn localize_acoustic_beacon(
    observations: &[ReceiverObservation],
    initial_guess: Option<Vec3>,
    config: &BeaconSolverConfig,
) -> Result<BeaconEstimate, AcousticBeaconError> {
    config.validate()?;
    let min_req = match config.mode {
        SolverMode::Plan2D => 3,
        SolverMode::Spatial3D => 4,
    };
    let ref_idx = validate_observations(observations, min_req)?;
    let base = initial_position(observations, initial_guess)?;
    let dir = observations[ref_idx].position.sub(base);
    let seeds = if initial_guess.is_some() {
        vec![base]
    } else {
        vec![base, base.add(dir.scale(1.5)), base.add(dir.scale(3.0))]
    };
    let mut best: Option<(Vec3, f64, usize, bool)> = None;
    let mut last_err = AcousticBeaconError::SingularGeometry;
    for seed in seeds {
        match run_lm_seed(seed, observations, ref_idx, config) {
            Ok(res) if best.map_or(true, |b| res.1 < b.1) => best = Some(res),
            Ok(_) => {}
            Err(e) => last_err = e,
        }
    }
    let (pos, rms_residual_m, iterations, raw_conv) = best.ok_or(last_err)?;
    let converged = raw_conv && rms_residual_m <= config.residual_scale_m * 2.0;
    let confidence = compute_residual_confidence(
        rms_residual_m,
        observations.len(),
        min_req,
        converged,
        config.residual_scale_m,
    );
    Ok(BeaconEstimate {
        position: pos,
        rms_residual_m,
        confidence,
        iterations,
        converged,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn synth_obs(
        coords: &[(u32, Vec3)],
        src: Vec3,
        t0: f64,
        speed: f64,
    ) -> Vec<ReceiverObservation> {
        coords
            .iter()
            .map(|&(id, pos)| ReceiverObservation {
                receiver_id: id,
                position: pos,
                arrival_time_s: t0 + src.sub(pos).norm() / speed,
                snr_db: 20.0,
            })
            .collect()
    }

    #[test]
    fn validates_config_and_temp_speed() {
        let bad = BeaconSolverConfig {
            speed_of_sound_mps: 0.0,
            ..Default::default()
        };
        assert_eq!(bad.validate(), Err(AcousticBeaconError::InvalidConfig));
        let c20 = speed_of_sound_from_temp_c(20.0).unwrap();
        let expected_c20 = 331.3 * (1.0 + 20.0 / 273.15_f64).sqrt();
        assert!((c20 - expected_c20).abs() < 1e-9);
        assert_eq!(
            speed_of_sound_from_temp_c(120.0),
            Err(AcousticBeaconError::InvalidConfig)
        );
    }

    #[test]
    fn range_difference_and_confidence_behave_monotonically() {
        let rd = tdoa_range_difference_m(1.01, 1.00, 343.0).unwrap();
        assert!((rd - 3.43).abs() < 1e-6);
        assert_eq!(
            tdoa_range_difference_m(f64::NAN, 1.0, 343.0),
            Err(AcousticBeaconError::InvalidMeasurement)
        );
        let c_clean = compute_residual_confidence(0.05, 5, 4, true, 1.5);
        let c_noisy = compute_residual_confidence(2.5, 5, 4, true, 1.5);
        assert!(c_clean > 0.9 && c_noisy < c_clean);
    }

    #[test]
    fn localizes_2d_and_3d_beacons_accurately() {
        let rx_2d = vec![
            (1, Vec3::new(0.0, 0.0, 10.0)),
            (2, Vec3::new(100.0, 0.0, 10.0)),
            (3, Vec3::new(0.0, 100.0, 10.0)),
            (4, Vec3::new(100.0, 100.0, 10.0)),
        ];
        let src_2d = Vec3::new(32.0, 68.0, 10.0);
        let obs_2d = synth_obs(&rx_2d, src_2d, 10.0, DEFAULT_SPEED_OF_SOUND_MPS);
        let cfg_2d = BeaconSolverConfig {
            mode: SolverMode::Plan2D,
            ..Default::default()
        };
        let est_2d = localize_acoustic_beacon(&obs_2d, None, &cfg_2d).unwrap();
        assert!(est_2d.converged && est_2d.position.sub(src_2d).norm() < 0.05);

        let rx_3d = vec![
            (1, Vec3::new(0.0, 0.0, 0.0)),
            (2, Vec3::new(120.0, 0.0, 15.0)),
            (3, Vec3::new(0.0, 120.0, 25.0)),
            (4, Vec3::new(120.0, 120.0, 5.0)),
            (5, Vec3::new(60.0, 60.0, 90.0)),
        ];
        let src_3d = Vec3::new(45.0, 75.0, 38.0);
        let obs_3d = synth_obs(&rx_3d, src_3d, 2.5, DEFAULT_SPEED_OF_SOUND_MPS);
        let est_3d =
            localize_acoustic_beacon(&obs_3d, None, &BeaconSolverConfig::default()).unwrap();
        assert!(est_3d.converged && est_3d.position.sub(src_3d).norm() < 0.05);
        assert!(est_3d.confidence > 0.95 && est_3d.rms_residual_m < 0.02);
    }

    #[test]
    fn rejects_insufficient_or_singular_geometry_and_tracks_noise() {
        let colinear = vec![
            (1, Vec3::new(0.0, 0.0, 0.0)),
            (2, Vec3::new(40.0, 0.0, 0.0)),
            (3, Vec3::new(80.0, 0.0, 0.0)),
        ];
        let obs_col = synth_obs(&colinear, Vec3::new(30.0, 25.0, 0.0), 0.0, 343.0);
        let cfg_2d = BeaconSolverConfig {
            mode: SolverMode::Plan2D,
            ..Default::default()
        };
        assert_eq!(
            localize_acoustic_beacon(&obs_col[..2], None, &cfg_2d),
            Err(AcousticBeaconError::InsufficientReceivers)
        );
        assert_eq!(
            localize_acoustic_beacon(&obs_col, None, &cfg_2d),
            Err(AcousticBeaconError::SingularGeometry)
        );
    }

    #[test]
    fn speed_of_sound_matches_ideal_gas_relation_across_range() {
        for temp_c in [-80.0_f64, -40.0, 0.0, 20.0, 80.0] {
            let actual = speed_of_sound_from_temp_c(temp_c).unwrap();
            let expected = 331.3 * (1.0 + temp_c / 273.15).sqrt();
            assert!(
                (actual - expected).abs() < 1e-9,
                "temp_c={temp_c}: actual={actual}, expected={expected}"
            );
        }

        let ideal_m40 = 331.3 * (1.0 - 40.0 / 273.15_f64).sqrt();
        let rx = vec![
            (1, Vec3::new(0.0, 0.0, 0.0)),
            (2, Vec3::new(400.0, 0.0, 10.0)),
            (3, Vec3::new(0.0, 400.0, 20.0)),
            (4, Vec3::new(400.0, 400.0, 5.0)),
            (5, Vec3::new(200.0, 200.0, 80.0)),
            (6, Vec3::new(100.0, 300.0, 40.0)),
        ];
        let src = Vec3::new(180.0, 220.0, 25.0);
        let obs = synth_obs(&rx, src, 1.0, ideal_m40);
        let cfg = BeaconSolverConfig {
            speed_of_sound_mps: speed_of_sound_from_temp_c(-40.0).unwrap(),
            ..Default::default()
        };
        let est = localize_acoustic_beacon(&obs, None, &cfg).unwrap();
        assert!(est.converged && est.position.sub(src).norm() < 1e-3);
    }

    #[test]
    fn localizes_beacons_outside_square_array_hull() {
        let rx_2d = vec![
            (1, Vec3::new(0.0, 0.0, 10.0)),
            (2, Vec3::new(100.0, 0.0, 10.0)),
            (3, Vec3::new(0.0, 100.0, 10.0)),
            (4, Vec3::new(100.0, 100.0, 10.0)),
        ];
        let cfg_2d = BeaconSolverConfig {
            mode: SolverMode::Plan2D,
            ..Default::default()
        };
        for src in [
            Vec3::new(200.0, 200.0, 10.0),
            Vec3::new(400.0, 400.0, 10.0),
            Vec3::new(-300.0, -300.0, 10.0),
        ] {
            let obs = synth_obs(&rx_2d, src, 5.0, DEFAULT_SPEED_OF_SOUND_MPS);
            let est = localize_acoustic_beacon(&obs, None, &cfg_2d).unwrap();
            let err_m = est.position.sub(src).norm();
            assert!(
                est.converged && err_m < 0.05 && est.rms_residual_m < 0.02,
                "src={src:?} est={est:?} err_m={err_m}"
            );
        }
    }
}
