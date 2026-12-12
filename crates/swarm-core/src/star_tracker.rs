//! Lost-in-space star triangle matcher and Wahba attitude estimator.

use crate::vec3::Vec3;
use std::f64::consts::PI;

/// Errors returned by star catalog construction and lost-in-space matching.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StarTrackerError {
    NonFiniteInput,
    DegenerateVector,
    EmptyCatalog,
    InsufficientStars,
    DuplicateCatalogId,
    DegenerateTriangle,
    InvalidConfig(&'static str),
    NoMatchFound,
}

/// Inertial-frame catalog star entry.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CatalogStar {
    pub id: u32,
    pub dir_inertial: Vec3,
    pub magnitude: f64,
}

/// Body-frame observed star centroid direction.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StarObservation {
    pub dir_body: Vec3,
    pub weight: f64,
}

/// Tuning parameters for lost-in-space triangle matching and verification.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StarTrackerConfig {
    pub angle_tol_rad: f64,
    pub min_separation_rad: f64,
    pub max_fov_rad: f64,
    pub residual_tol_rad: f64,
    pub min_matched_stars: usize,
}

impl Default for StarTrackerConfig {
    fn default() -> Self {
        Self {
            angle_tol_rad: 0.004,
            min_separation_rad: 0.02,
            max_fov_rad: PI,
            residual_tol_rad: 0.006,
            min_matched_stars: 3,
        }
    }
}

impl StarTrackerConfig {
    /// Validates tolerances, angular bounds, and minimum star count.
    pub fn validate(&self) -> Result<(), StarTrackerError> {
        let vals = [
            self.angle_tol_rad,
            self.min_separation_rad,
            self.max_fov_rad,
            self.residual_tol_rad,
        ];
        if vals.iter().any(|v| !v.is_finite()) {
            return Err(StarTrackerError::NonFiniteInput);
        }
        if self.angle_tol_rad <= 0.0 || self.residual_tol_rad <= 0.0 {
            return Err(StarTrackerError::InvalidConfig(
                "tolerances must be positive",
            ));
        }
        if self.min_separation_rad <= 0.0
            || self.min_separation_rad >= self.max_fov_rad
            || self.max_fov_rad > PI
        {
            return Err(StarTrackerError::InvalidConfig(
                "invalid separation or fov range",
            ));
        }
        if self.min_matched_stars < 3 {
            return Err(StarTrackerError::InvalidConfig(
                "min_matched_stars must be >= 3",
            ));
        }
        Ok(())
    }
}

/// Normalizes a finite 3D vector to unit length.
pub fn normalize_vec(v: Vec3) -> Result<Vec3, StarTrackerError> {
    if !v.x.is_finite() || !v.y.is_finite() || !v.z.is_finite() {
        return Err(StarTrackerError::NonFiniteInput);
    }
    let n = v.norm();
    if n < 1e-12 {
        return Err(StarTrackerError::DegenerateVector);
    }
    Ok(v.scale(1.0 / n))
}

fn cross_vec(a: Vec3, b: Vec3) -> Vec3 {
    Vec3::new(
        a.y * b.z - a.z * b.y,
        a.z * b.x - a.x * b.z,
        a.x * b.y - a.y * b.x,
    )
}

/// Computes numerically accurate angular separation in `[0, PI]` radians.
pub fn angular_separation_rad(a: Vec3, b: Vec3) -> Result<f64, StarTrackerError> {
    let ua = normalize_vec(a)?;
    let ub = normalize_vec(b)?;
    Ok(cross_vec(ua, ub).norm().atan2(ua.dot(ub)))
}

impl CatalogStar {
    /// Creates a catalog star after normalizing its inertial direction.
    pub fn new(id: u32, dir_inertial: Vec3, magnitude: f64) -> Result<Self, StarTrackerError> {
        if !magnitude.is_finite() {
            return Err(StarTrackerError::NonFiniteInput);
        }
        Ok(Self {
            id,
            dir_inertial: normalize_vec(dir_inertial)?,
            magnitude,
        })
    }

    /// Creates a catalog star from right ascension and declination in radians.
    pub fn from_ra_dec(
        id: u32,
        ra_rad: f64,
        dec_rad: f64,
        magnitude: f64,
    ) -> Result<Self, StarTrackerError> {
        if !ra_rad.is_finite() || !dec_rad.is_finite() {
            return Err(StarTrackerError::NonFiniteInput);
        }
        let (s_dec, c_dec) = dec_rad.sin_cos();
        let (s_ra, c_ra) = ra_rad.sin_cos();
        Self::new(id, Vec3::new(c_dec * c_ra, c_dec * s_ra, s_dec), magnitude)
    }
}

impl StarObservation {
    /// Creates a normalized body-frame star observation with positive weight.
    pub fn new(dir_body: Vec3, weight: f64) -> Result<Self, StarTrackerError> {
        if !weight.is_finite() {
            return Err(StarTrackerError::NonFiniteInput);
        }
        if weight <= 0.0 {
            return Err(StarTrackerError::InvalidConfig(
                "observation weight must be positive",
            ));
        }
        Ok(Self {
            dir_body: normalize_vec(dir_body)?,
            weight,
        })
    }
}

/// 3x3 proper orthogonal attitude matrix mapping inertial to body frame.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AttitudeMatrix {
    pub rows: [[f64; 3]; 3],
}

impl AttitudeMatrix {
    /// Returns the 3x3 identity attitude matrix.
    pub const fn identity() -> Self {
        Self {
            rows: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
        }
    }

    /// Rotates a 3D vector from inertial frame to body frame.
    pub fn rotate(&self, v: Vec3) -> Vec3 {
        let r = &self.rows;
        Vec3::new(
            r[0][0] * v.x + r[0][1] * v.y + r[0][2] * v.z,
            r[1][0] * v.x + r[1][1] * v.y + r[1][2] * v.z,
            r[2][0] * v.x + r[2][1] * v.y + r[2][2] * v.z,
        )
    }

    /// Returns the transpose (inverse) attitude matrix.
    pub fn transpose(&self) -> Self {
        let r = &self.rows;
        Self {
            rows: [
                [r[0][0], r[1][0], r[2][0]],
                [r[0][1], r[1][1], r[2][1]],
                [r[0][2], r[1][2], r[2][2]],
            ],
        }
    }

    /// Computes the determinant of the 3x3 matrix.
    pub fn determinant(&self) -> f64 {
        let r = &self.rows;
        r[0][0] * (r[1][1] * r[2][2] - r[1][2] * r[2][1])
            - r[0][1] * (r[1][0] * r[2][2] - r[1][2] * r[2][0])
            + r[0][2] * (r[1][0] * r[2][1] - r[1][1] * r[2][0])
    }

    /// Computes the geodesic rotation angle in `[0, PI]` between two attitudes.
    pub fn angular_distance_rad(&self, other: &Self) -> f64 {
        let a = &self.rows;
        let b = &other.rows;
        let trace = (0..3)
            .map(|i| a[i][0] * b[i][0] + a[i][1] * b[i][1] + a[i][2] * b[i][2])
            .sum::<f64>();
        ((trace - 1.0) * 0.5).clamp(-1.0, 1.0).acos()
    }
}

/// Indexed three-star triangle signature sorted by inter-star angular distance.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CatalogTriangle {
    pub star_indices: [usize; 3],
    pub sides_rad: [f64; 3],
}

/// Indexed unit-vector star catalog for lost-in-space triangle matching.
#[derive(Debug, Clone, PartialEq)]
pub struct StarCatalog {
    stars: Vec<CatalogStar>,
    triangles: Vec<CatalogTriangle>,
}

fn sorted_sides_rad(a: Vec3, b: Vec3, c: Vec3) -> Result<[f64; 3], StarTrackerError> {
    let mut sides = [
        angular_separation_rad(a, b)?,
        angular_separation_rad(b, c)?,
        angular_separation_rad(a, c)?,
    ];
    sides.sort_by(|x, y| x.total_cmp(y));
    Ok(sides)
}

impl StarCatalog {
    /// Returns the normalized catalog stars.
    pub fn stars(&self) -> &[CatalogStar] {
        &self.stars
    }

    /// Returns the sorted catalog triangle signatures.
    pub fn triangles(&self) -> &[CatalogTriangle] {
        &self.triangles
    }

    /// Builds an indexed star catalog with angular triangle bounds.
    pub fn build(
        stars: &[CatalogStar],
        min_separation_rad: f64,
        max_fov_rad: f64,
    ) -> Result<Self, StarTrackerError> {
        if stars.is_empty() {
            return Err(StarTrackerError::EmptyCatalog);
        }
        if stars.len() < 3 {
            return Err(StarTrackerError::InsufficientStars);
        }
        if !min_separation_rad.is_finite() || !max_fov_rad.is_finite() {
            return Err(StarTrackerError::NonFiniteInput);
        }
        if min_separation_rad <= 0.0 || min_separation_rad >= max_fov_rad || max_fov_rad > PI {
            return Err(StarTrackerError::InvalidConfig(
                "invalid separation or fov range",
            ));
        }
        let mut norm_stars = Vec::with_capacity(stars.len());
        for (idx, s) in stars.iter().enumerate() {
            if stars[..idx].iter().any(|prev| prev.id == s.id) {
                return Err(StarTrackerError::DuplicateCatalogId);
            }
            norm_stars.push(CatalogStar::new(s.id, s.dir_inertial, s.magnitude)?);
        }
        let mut triangles = Vec::new();
        for i in 0..norm_stars.len() {
            for j in (i + 1)..norm_stars.len() {
                for k in (j + 1)..norm_stars.len() {
                    let (a, b, c) = (
                        norm_stars[i].dir_inertial,
                        norm_stars[j].dir_inertial,
                        norm_stars[k].dir_inertial,
                    );
                    if cross_vec(a, b).dot(c).abs() < 1e-6 {
                        continue;
                    }
                    let sides = sorted_sides_rad(a, b, c)?;
                    if sides[0] >= min_separation_rad && sides[2] <= max_fov_rad {
                        triangles.push(CatalogTriangle {
                            star_indices: [i, j, k],
                            sides_rad: sides,
                        });
                    }
                }
            }
        }
        triangles.sort_by(|x, y| x.sides_rad[0].total_cmp(&y.sides_rad[0]));
        Ok(Self {
            stars: norm_stars,
            triangles,
        })
    }

    /// Builds a star catalog using default minimum separation and full-sky FOV bounds.
    pub fn from_stars(stars: &[CatalogStar]) -> Result<Self, StarTrackerError> {
        let cfg = StarTrackerConfig::default();
        Self::build(stars, cfg.min_separation_rad, cfg.max_fov_rad)
    }

    /// Queries candidate catalog triangles matching sorted side lengths within `tol_rad`.
    pub fn query_triangle(&self, sides_rad: [f64; 3], tol_rad: f64) -> Vec<&CatalogTriangle> {
        let lo = self
            .triangles
            .partition_point(|t| t.sides_rad[0] < sides_rad[0] - tol_rad);
        let hi = self
            .triangles
            .partition_point(|t| t.sides_rad[0] <= sides_rad[0] + tol_rad);
        self.triangles[lo..hi]
            .iter()
            .filter(|t| {
                (t.sides_rad[1] - sides_rad[1]).abs() <= tol_rad
                    && (t.sides_rad[2] - sides_rad[2]).abs() <= tol_rad
            })
            .collect()
    }
}

fn triad_basis(v1: Vec3, v2: Vec3) -> Result<[Vec3; 3], StarTrackerError> {
    let e1 = normalize_vec(v1)?;
    let u2 = normalize_vec(v2)?;
    let c = cross_vec(e1, u2);
    if c.norm() < 1e-8 {
        return Err(StarTrackerError::DegenerateTriangle);
    }
    let e2 = normalize_vec(c)?;
    let e3 = cross_vec(e1, e2);
    Ok([e1, e2, e3])
}

/// Estimates an inertial-to-body attitude matrix from two non-collinear star pairs via TRIAD.
pub fn estimate_triad_attitude(
    body_pair: (Vec3, Vec3),
    inertial_pair: (Vec3, Vec3),
) -> Result<AttitudeMatrix, StarTrackerError> {
    let mb = triad_basis(body_pair.0, body_pair.1)?;
    let mr = triad_basis(inertial_pair.0, inertial_pair.1)?;
    let mut rows = [[0.0; 3]; 3];
    for c in 0..3 {
        let b = [mb[c].x, mb[c].y, mb[c].z];
        let r = [mr[c].x, mr[c].y, mr[c].z];
        for row in 0..3 {
            for col in 0..3 {
                rows[row][col] += b[row] * r[col];
            }
        }
    }
    Ok(AttitudeMatrix { rows })
}

fn jacobi_max_eigenvector_4x4(mut a: [[f64; 4]; 4]) -> [f64; 4] {
    let mut v = [
        [1.0, 0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ];
    for _ in 0..32 {
        let (mut p, mut q, mut max_off) = (0, 1, 0.0);
        for i in 0..4 {
            for j in (i + 1)..4 {
                if a[i][j].abs() > max_off {
                    max_off = a[i][j].abs();
                    p = i;
                    q = j;
                }
            }
        }
        if max_off < 1e-14 {
            break;
        }
        let tau = (a[q][q] - a[p][p]) / (2.0 * a[p][q]);
        let t = if tau >= 0.0 {
            1.0 / (tau + (1.0 + tau * tau).sqrt())
        } else {
            -1.0 / (-tau + (1.0 + tau * tau).sqrt())
        };
        let c = 1.0 / (1.0 + t * t).sqrt();
        let s = t * c;
        let (app, aqq, apq) = (a[p][p], a[q][q], a[p][q]);
        a[p][p] = app - t * apq;
        a[q][q] = aqq + t * apq;
        a[p][q] = 0.0;
        a[q][p] = 0.0;
        for r in 0..4 {
            if r != p && r != q {
                let (arp, arq) = (a[r][p], a[r][q]);
                a[r][p] = c * arp - s * arq;
                a[p][r] = a[r][p];
                a[r][q] = s * arp + c * arq;
                a[q][r] = a[r][q];
            }
            let (vrp, vrq) = (v[r][p], v[r][q]);
            v[r][p] = c * vrp - s * vrq;
            v[r][q] = s * vrp + c * vrq;
        }
    }
    let best = (0..4)
        .max_by(|&i, &j| a[i][i].total_cmp(&a[j][j]).then(j.cmp(&i)))
        .unwrap_or(0);
    [v[0][best], v[1][best], v[2][best], v[3][best]]
}

fn quat_to_attitude(q: [f64; 4]) -> AttitudeMatrix {
    let n = (q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]).sqrt();
    let (w, x, y, z) = (q[0] / n, q[1] / n, q[2] / n, q[3] / n);
    AttitudeMatrix {
        rows: [
            [
                w * w + x * x - y * y - z * z,
                2.0 * (x * y - w * z),
                2.0 * (x * z + w * y),
            ],
            [
                2.0 * (x * y + w * z),
                w * w - x * x + y * y - z * z,
                2.0 * (y * z - w * x),
            ],
            [
                2.0 * (x * z - w * y),
                2.0 * (y * z + w * x),
                w * w - x * x - y * y + z * z,
            ],
        ],
    }
}

/// Solves Wahba's attitude problem from weighted `(body, inertial, weight)` pairs via Davenport q-method.
pub fn solve_wahba_attitude(
    pairs: &[(Vec3, Vec3, f64)],
) -> Result<AttitudeMatrix, StarTrackerError> {
    if pairs.len() < 2 {
        return Err(StarTrackerError::InsufficientStars);
    }
    let mut b = [[0.0; 3]; 3];
    for &(vb, vr, weight) in pairs {
        if !weight.is_finite() || weight <= 0.0 {
            return Err(StarTrackerError::InvalidConfig(
                "pair weights must be positive and finite",
            ));
        }
        let ub = normalize_vec(vb)?;
        let ur = normalize_vec(vr)?;
        let (bv, rv) = ([ub.x, ub.y, ub.z], [ur.x, ur.y, ur.z]);
        for i in 0..3 {
            for j in 0..3 {
                b[i][j] += weight * bv[i] * rv[j];
            }
        }
    }
    let sigma = b[0][0] + b[1][1] + b[2][2];
    let z = [b[2][1] - b[1][2], b[0][2] - b[2][0], b[1][0] - b[0][1]];
    let mut k = [[0.0; 4]; 4];
    k[0][0] = sigma;
    for i in 0..3 {
        k[0][i + 1] = z[i];
        k[i + 1][0] = z[i];
        for j in 0..3 {
            k[i + 1][j + 1] = b[i][j] + b[j][i] - if i == j { sigma } else { 0.0 };
        }
    }
    Ok(quat_to_attitude(jacobi_max_eigenvector_4x4(k)))
}

/// Matched body-frame observation and catalog star entry.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StarMatch {
    pub obs_index: usize,
    pub catalog_id: u32,
    pub angular_residual_rad: f64,
}

/// Lost-in-space attitude estimation solution and verification metrics.
#[derive(Debug, Clone, PartialEq)]
pub struct AttitudeEstimate {
    pub rotation: AttitudeMatrix,
    pub matches: Vec<StarMatch>,
    pub rms_residual_rad: f64,
    pub max_residual_rad: f64,
}

fn match_observations(
    catalog: &StarCatalog,
    obs: &[StarObservation],
    rot: &AttitudeMatrix,
    residual_tol_rad: f64,
) -> Result<(Vec<StarMatch>, f64, f64), StarTrackerError> {
    let mut used_cat = vec![false; catalog.stars().len()];
    let mut matches = Vec::new();
    let (mut sq_sum, mut max_res) = (0.0, 0.0_f64);
    for (oi, o) in obs.iter().enumerate() {
        let mut best: Option<(usize, f64)> = None;
        for (ci, cs) in catalog.stars().iter().enumerate() {
            if used_cat[ci] {
                continue;
            }
            let err = angular_separation_rad(o.dir_body, rot.rotate(cs.dir_inertial))?;
            if err <= residual_tol_rad && best.map_or(true, |(_, be)| err < be) {
                best = Some((ci, err));
            }
        }
        if let Some((ci, err)) = best {
            used_cat[ci] = true;
            sq_sum += err * err;
            max_res = max_res.max(err);
            matches.push(StarMatch {
                obs_index: oi,
                catalog_id: catalog.stars()[ci].id,
                angular_residual_rad: err,
            });
        }
    }
    let rms = if matches.is_empty() {
        0.0
    } else {
        (sq_sum / matches.len() as f64).sqrt()
    };
    Ok((matches, rms, max_res))
}

const PERMS_3: [[usize; 3]; 6] = [
    [0, 1, 2],
    [0, 2, 1],
    [1, 0, 2],
    [1, 2, 0],
    [2, 0, 1],
    [2, 1, 0],
];

fn score_triangle_candidate(
    catalog: &StarCatalog,
    obs: &[StarObservation],
    obs_idx: [usize; 3],
    cat_tri: &CatalogTriangle,
    cfg: &StarTrackerConfig,
) -> Result<Option<AttitudeEstimate>, StarTrackerError> {
    let stars = catalog.stars();
    let (b0, b1, b2) = (
        obs[obs_idx[0]].dir_body,
        obs[obs_idx[1]].dir_body,
        obs[obs_idx[2]].dir_body,
    );
    let (d01, d12, d02) = (
        angular_separation_rad(b0, b1)?,
        angular_separation_rad(b1, b2)?,
        angular_separation_rad(b0, b2)?,
    );
    let mut best: Option<AttitudeEstimate> = None;
    for p in PERMS_3 {
        let (r0, r1, r2) = (
            stars[cat_tri.star_indices[p[0]]].dir_inertial,
            stars[cat_tri.star_indices[p[1]]].dir_inertial,
            stars[cat_tri.star_indices[p[2]]].dir_inertial,
        );
        if (angular_separation_rad(r0, r1)? - d01).abs() > cfg.angle_tol_rad
            || (angular_separation_rad(r1, r2)? - d12).abs() > cfg.angle_tol_rad
            || (angular_separation_rad(r0, r2)? - d02).abs() > cfg.angle_tol_rad
        {
            continue;
        }
        let Ok(rot) = estimate_triad_attitude((b0, b1), (r0, r1)) else {
            continue;
        };
        if angular_separation_rad(b2, rot.rotate(r2))? > cfg.residual_tol_rad {
            continue;
        }
        let (matches, rms, max_res) = match_observations(catalog, obs, &rot, cfg.residual_tol_rad)?;
        if matches.len() >= cfg.min_matched_stars {
            let replace = best.as_ref().map_or(true, |cur| {
                matches.len() > cur.matches.len()
                    || (matches.len() == cur.matches.len() && rms < cur.rms_residual_rad)
            });
            if replace {
                best = Some(AttitudeEstimate {
                    rotation: rot,
                    matches,
                    rms_residual_rad: rms,
                    max_residual_rad: max_res,
                });
            }
        }
    }
    Ok(best)
}

fn refine_with_wahba(
    catalog: &StarCatalog,
    obs: &[StarObservation],
    est: &AttitudeEstimate,
    residual_tol_rad: f64,
) -> Result<AttitudeEstimate, StarTrackerError> {
    let mut pairs = Vec::with_capacity(est.matches.len());
    for m in &est.matches {
        if let Some(cs) = catalog.stars().iter().find(|s| s.id == m.catalog_id) {
            pairs.push((
                obs[m.obs_index].dir_body,
                cs.dir_inertial,
                obs[m.obs_index].weight,
            ));
        }
    }
    let rotation = solve_wahba_attitude(&pairs)?;
    let (matches, rms_residual_rad, max_residual_rad) =
        match_observations(catalog, obs, &rotation, residual_tol_rad)?;
    Ok(AttitudeEstimate {
        rotation,
        matches,
        rms_residual_rad,
        max_residual_rad,
    })
}

/// Solves lost-in-space attitude from body-frame star observations against a catalog.
pub fn solve_lost_in_space(
    catalog: &StarCatalog,
    observations: &[StarObservation],
    cfg: &StarTrackerConfig,
) -> Result<AttitudeEstimate, StarTrackerError> {
    cfg.validate()?;
    if observations.len() < cfg.min_matched_stars {
        return Err(StarTrackerError::InsufficientStars);
    }
    let obs: Vec<StarObservation> = observations
        .iter()
        .map(|o| StarObservation::new(o.dir_body, o.weight))
        .collect::<Result<_, _>>()?;
    let mut best: Option<AttitudeEstimate> = None;
    for i in 0..obs.len() {
        for j in (i + 1)..obs.len() {
            for k in (j + 1)..obs.len() {
                let (a, b, c) = (obs[i].dir_body, obs[j].dir_body, obs[k].dir_body);
                if cross_vec(a, b).dot(c).abs() < 1e-6 {
                    continue;
                }
                let sides = sorted_sides_rad(a, b, c)?;
                if sides[0] < cfg.min_separation_rad || sides[2] > cfg.max_fov_rad {
                    continue;
                }
                for tri in catalog.query_triangle(sides, cfg.angle_tol_rad) {
                    if let Some(cand) =
                        score_triangle_candidate(catalog, &obs, [i, j, k], tri, cfg)?
                    {
                        let better = best.as_ref().map_or(true, |cur| {
                            cand.matches.len() > cur.matches.len()
                                || (cand.matches.len() == cur.matches.len()
                                    && cand.rms_residual_rad < cur.rms_residual_rad)
                        });
                        if better {
                            best = Some(cand);
                        }
                    }
                }
            }
        }
    }
    let candidate = best.ok_or(StarTrackerError::NoMatchFound)?;
    let refined = refine_with_wahba(catalog, &obs, &candidate, cfg.residual_tol_rad)?;
    if refined.matches.len() >= cfg.min_matched_stars {
        Ok(refined)
    } else {
        Ok(candidate)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn test_stars() -> Vec<CatalogStar> {
        vec![
            CatalogStar::from_ra_dec(101, 0.10, 0.25, 1.2).unwrap(),
            CatalogStar::from_ra_dec(102, 0.65, 0.18, 2.0).unwrap(),
            CatalogStar::from_ra_dec(103, 0.35, 0.72, 1.8).unwrap(),
            CatalogStar::from_ra_dec(104, 1.15, -0.10, 2.4).unwrap(),
            CatalogStar::from_ra_dec(105, -0.40, 0.45, 2.9).unwrap(),
            CatalogStar::from_ra_dec(106, 0.85, 0.65, 3.1).unwrap(),
        ]
    }

    fn axis_angle_matrix(axis: Vec3, angle: f64) -> AttitudeMatrix {
        let u = normalize_vec(axis).unwrap();
        let (s, c) = (angle * 0.5).sin_cos();
        quat_to_attitude([c, u.x * s, u.y * s, u.z * s])
    }

    #[test]
    fn catalog_indexing_and_triad_wahba_recover_rotation() {
        let stars = test_stars();
        let cat = StarCatalog::from_stars(&stars).unwrap();
        assert_eq!(cat.stars().len(), 6);
        assert_eq!(cat.triangles().len(), 20);
        let q = sorted_sides_rad(
            stars[0].dir_inertial,
            stars[1].dir_inertial,
            stars[2].dir_inertial,
        )
        .unwrap();
        assert!(!cat.query_triangle(q, 1e-4).is_empty());

        let r_true = axis_angle_matrix(Vec3::new(0.4, -0.7, 0.5), 1.12);
        let b0 = r_true.rotate(stars[0].dir_inertial);
        let b1 = r_true.rotate(stars[1].dir_inertial);
        let b2 = r_true.rotate(stars[2].dir_inertial);
        let r_triad =
            estimate_triad_attitude((b0, b1), (stars[0].dir_inertial, stars[1].dir_inertial))
                .unwrap();
        assert!(r_triad.angular_distance_rad(&r_true) < 1e-11);
        let r_wahba = solve_wahba_attitude(&[
            (b0, stars[0].dir_inertial, 1.0),
            (b1, stars[1].dir_inertial, 2.0),
            (b2, stars[2].dir_inertial, 1.5),
        ])
        .unwrap();
        assert!((r_wahba.determinant() - 1.0).abs() < 1e-12);
        assert!(r_wahba.angular_distance_rad(&r_true) < 1e-11);
    }

    #[test]
    fn identical_pairs_keep_identity_on_repeated_eigenvalue() {
        let x = Vec3::new(1.0, 0.0, 0.0);
        let r = solve_wahba_attitude(&[(x, x, 1.0), (x, x, 1.0)]).unwrap();
        let y = r.rotate(Vec3::new(0.0, 1.0, 0.0));
        assert!(y.x.abs() < 1e-9);
        assert!((y.y - 1.0).abs() < 1e-9);
        assert!(y.z.abs() < 1e-9);
    }

    #[test]
    fn lost_in_space_recovers_attitude_with_outliers_and_noise() {
        let stars = test_stars();
        let cat = StarCatalog::from_stars(&stars).unwrap();
        let r_true = axis_angle_matrix(Vec3::new(-0.3, 0.8, 0.5), 2.15);
        let obs = vec![
            StarObservation::new(r_true.rotate(stars[4].dir_inertial), 1.0).unwrap(),
            StarObservation::new(Vec3::new(-0.9, -0.3, -0.2), 0.5).unwrap(),
            StarObservation::new(
                r_true
                    .rotate(stars[1].dir_inertial)
                    .add(Vec3::new(0.0004, -0.0003, 0.0)),
                1.5,
            )
            .unwrap(),
            StarObservation::new(
                r_true
                    .rotate(stars[0].dir_inertial)
                    .add(Vec3::new(-0.0002, 0.0004, 0.0)),
                2.0,
            )
            .unwrap(),
            StarObservation::new(r_true.rotate(stars[3].dir_inertial), 1.2).unwrap(),
        ];
        let est = solve_lost_in_space(&cat, &obs, &StarTrackerConfig::default()).unwrap();
        assert_eq!(est.matches.len(), 4);
        assert!(est.rotation.angular_distance_rad(&r_true) < 1e-3);
        assert!(est.rms_residual_rad < 1e-3);
        let ids: Vec<u32> = est.matches.iter().map(|m| m.catalog_id).collect();
        assert_eq!(ids, vec![105, 102, 101, 104]);
    }

    #[test]
    fn rejects_invalid_inputs_and_unmatched_constellations() {
        assert_eq!(
            StarCatalog::from_stars(&[]),
            Err(StarTrackerError::EmptyCatalog)
        );
        let stars = test_stars();
        assert_eq!(
            StarCatalog::from_stars(&stars[..2]),
            Err(StarTrackerError::InsufficientStars)
        );
        let dup = vec![stars[0], stars[0], stars[1]];
        assert_eq!(
            StarCatalog::from_stars(&dup),
            Err(StarTrackerError::DuplicateCatalogId)
        );
        assert_eq!(
            normalize_vec(Vec3::new(0.0, 0.0, 0.0)),
            Err(StarTrackerError::DegenerateVector)
        );
        assert_eq!(
            normalize_vec(Vec3::new(f64::NAN, 1.0, 0.0)),
            Err(StarTrackerError::NonFiniteInput)
        );
        let bad_cfg = StarTrackerConfig {
            min_matched_stars: 2,
            ..StarTrackerConfig::default()
        };
        assert!(matches!(
            bad_cfg.validate(),
            Err(StarTrackerError::InvalidConfig(_))
        ));
        let cat = StarCatalog::from_stars(&stars).unwrap();
        let unmatched = vec![
            StarObservation::new(Vec3::new(1.0, 0.0, 0.0), 1.0).unwrap(),
            StarObservation::new(Vec3::new(0.0, 1.0, 0.0), 1.0).unwrap(),
            StarObservation::new(Vec3::new(0.0, 0.0, 1.0), 1.0).unwrap(),
        ];
        assert_eq!(
            solve_lost_in_space(&cat, &unmatched, &StarTrackerConfig::default()),
            Err(StarTrackerError::NoMatchFound)
        );
    }

    #[test]
    #[rustfmt::skip]
    fn wahba_refinement_never_returns_fewer_than_min_matched_stars() {
        let stars: Vec<CatalogStar> = [
            (1016, -0.019975922731060435, 0.03306019283208686, -0.9992537146095319),
            (1004, 0.7393941664291139, 0.6715375193740217, -0.04830762593608928),
            (1000, 0.6241185821943926, 0.643271021277457, 0.44348437237891325),
        ]
        .into_iter()
        .map(|(id, x, y, z)| CatalogStar::new(id, Vec3::new(x, y, z), 1.0).unwrap())
        .collect();
        let cat = StarCatalog::from_stars(&stars).unwrap();
        let obs: Vec<StarObservation> = [
            (0.34510006868838194, 0.7118782387042765, 0.6162981316841675, 0.05),
            (-0.1883202738029442, -0.5414069195413121, 0.8203705528548647, 20.0),
            (-0.4093104859870265, -0.7999082239146014, 0.44145336803111324, 20.0),
        ]
        .into_iter()
        .map(|(x, y, z, w)| StarObservation::new(Vec3::new(x, y, z), w).unwrap())
        .collect();
        let cfg = StarTrackerConfig::default();
        let est = solve_lost_in_space(&cat, &obs, &cfg).unwrap();
        assert!(est.matches.len() >= cfg.min_matched_stars);
    }
}
