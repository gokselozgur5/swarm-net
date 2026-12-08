//! Concave 3D polygonal prism geofence with exact signed distance and push-out vectors.

use crate::poly_fence::Point2D;
use crate::vec3::Vec3;

/// Errors returned by 3D polygonal prism geofence construction and queries.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Geofence3DPolyError {
    InsufficientVertices,
    DegeneratePolygon,
    InvalidAltitudeBounds,
    NonFiniteInput,
}

/// Concave 3D polygonal prism defined by a 2D footprint and altitude bounds `[min_alt_m, max_alt_m]`.
#[derive(Debug, Clone, PartialEq)]
pub struct Geofence3DPrism {
    vertices: Vec<Point2D>,
    min_alt_m: f64,
    max_alt_m: f64,
}

impl Geofence3DPrism {
    /// Builds a validated 3D polygonal prism geofence.
    pub fn new(
        vertices: Vec<Point2D>,
        min_alt_m: f64,
        max_alt_m: f64,
    ) -> Result<Self, Geofence3DPolyError> {
        if vertices.len() < 3 {
            return Err(Geofence3DPolyError::InsufficientVertices);
        }
        if vertices
            .iter()
            .any(|v| !v.x.is_finite() || !v.y.is_finite())
        {
            return Err(Geofence3DPolyError::NonFiniteInput);
        }
        if !min_alt_m.is_finite() || !max_alt_m.is_finite() || min_alt_m >= max_alt_m {
            return Err(Geofence3DPolyError::InvalidAltitudeBounds);
        }
        if polygon_area_2d(&vertices) <= 1e-12 {
            return Err(Geofence3DPolyError::DegeneratePolygon);
        }
        Ok(Self {
            vertices,
            min_alt_m,
            max_alt_m,
        })
    }

    pub fn vertices(&self) -> &[Point2D] {
        &self.vertices
    }
    pub fn min_alt_m(&self) -> f64 {
        self.min_alt_m
    }
    pub fn max_alt_m(&self) -> f64 {
        self.max_alt_m
    }

    /// Returns true if `(x, y)` is inside or on the boundary of the 2D polygon via ray-casting.
    pub fn contains_2d(&self, x: f64, y: f64) -> Result<bool, Geofence3DPolyError> {
        if !x.is_finite() || !y.is_finite() {
            return Err(Geofence3DPolyError::NonFiniteInput);
        }
        Ok(self.contains_2d_raw(x, y))
    }

    /// Returns true if `point` lies inside or on the boundary of the 3D prism.
    pub fn contains(&self, point: Vec3) -> Result<bool, Geofence3DPolyError> {
        check_finite_vec3(point)?;
        Ok(point.z >= self.min_alt_m
            && point.z <= self.max_alt_m
            && self.contains_2d_raw(point.x, point.y))
    }

    /// Exact 3D Euclidean signed distance to the prism boundary (negative inside, zero on boundary, positive outside).
    pub fn signed_distance(&self, point: Vec3) -> Result<f64, Geofence3DPolyError> {
        check_finite_vec3(point)?;
        let (_, dist_2d) = self.nearest_edge_2d(point.x, point.y);
        let d_xy = if self.contains_2d_raw(point.x, point.y) {
            -dist_2d
        } else {
            dist_2d
        };
        let d_z = (self.min_alt_m - point.z).max(point.z - self.max_alt_m);
        Ok(d_xy.max(d_z).min(0.0) + (d_xy.max(0.0).powi(2) + d_z.max(0.0).powi(2)).sqrt())
    }

    /// Projects `point` onto the nearest point on the 3D prism boundary surface.
    pub fn nearest_boundary_point(&self, point: Vec3) -> Result<Vec3, Geofence3DPolyError> {
        check_finite_vec3(point)?;
        let (q2d, dist_2d) = self.nearest_edge_2d(point.x, point.y);
        let in_2d = self.contains_2d_raw(point.x, point.y);
        let in_alt = point.z >= self.min_alt_m && point.z <= self.max_alt_m;
        if in_2d && in_alt {
            let (d_bot, d_top) = (point.z - self.min_alt_m, self.max_alt_m - point.z);
            if dist_2d <= d_bot && dist_2d <= d_top {
                return Ok(Vec3::new(q2d.x, q2d.y, point.z));
            }
            let bz = if d_bot <= d_top {
                self.min_alt_m
            } else {
                self.max_alt_m
            };
            return Ok(Vec3::new(point.x, point.y, bz));
        }
        let (bx, by) = if in_2d {
            (point.x, point.y)
        } else {
            (q2d.x, q2d.y)
        };
        Ok(Vec3::new(
            bx,
            by,
            point.z.clamp(self.min_alt_m, self.max_alt_m),
        ))
    }

    /// Shortest displacement vector pushing an interior point out to the nearest boundary face; zero outside.
    pub fn push_out_vector(&self, point: Vec3) -> Result<Vec3, Geofence3DPolyError> {
        if !self.contains(point)? {
            return Ok(Vec3::default());
        }
        Ok(self.nearest_boundary_point(point)?.sub(point))
    }

    /// Shortest displacement vector pulling an exterior point back onto the prism boundary; zero inside.
    pub fn pull_in_vector(&self, point: Vec3) -> Result<Vec3, Geofence3DPolyError> {
        if self.contains(point)? {
            return Ok(Vec3::default());
        }
        Ok(self.nearest_boundary_point(point)?.sub(point))
    }

    fn nearest_edge_2d(&self, x: f64, y: f64) -> (Point2D, f64) {
        let n = self.vertices.len();
        let mut best = closest_on_segment_2d(x, y, self.vertices[n - 1], self.vertices[0]);
        for i in 1..n {
            let cand = closest_on_segment_2d(x, y, self.vertices[i - 1], self.vertices[i]);
            if cand.1 < best.1 {
                best = cand;
            }
        }
        best
    }

    fn contains_2d_raw(&self, x: f64, y: f64) -> bool {
        let mut inside = false;
        let n = self.vertices.len();
        for i in 0..n {
            let (vi, vj) = (self.vertices[i], self.vertices[(i + n - 1) % n]);
            if closest_on_segment_2d(x, y, vi, vj).1 <= 1e-12 {
                return true;
            }
            let cross = ((vi.y > y) != (vj.y > y))
                && (x < (vj.x - vi.x) * (y - vi.y) / (vj.y - vi.y) + vi.x);
            if cross {
                inside = !inside;
            }
        }
        inside
    }
}

fn check_finite_vec3(p: Vec3) -> Result<(), Geofence3DPolyError> {
    if p.x.is_finite() && p.y.is_finite() && p.z.is_finite() {
        Ok(())
    } else {
        Err(Geofence3DPolyError::NonFiniteInput)
    }
}

fn closest_on_segment_2d(px: f64, py: f64, a: Point2D, b: Point2D) -> (Point2D, f64) {
    let (dx, dy) = (b.x - a.x, b.y - a.y);
    let len_sq = dx * dx + dy * dy;
    let t = if len_sq > 1e-24 {
        ((px - a.x) * dx + (py - a.y) * dy) / len_sq
    } else {
        0.0
    }
    .clamp(0.0, 1.0);
    let q = Point2D {
        x: a.x + t * dx,
        y: a.y + t * dy,
    };
    (q, ((px - q.x).powi(2) + (py - q.y).powi(2)).sqrt())
}

fn polygon_area_2d(v: &[Point2D]) -> f64 {
    let s: f64 = (0..v.len())
        .map(|i| v[i].x * v[(i + 1) % v.len()].y - v[(i + 1) % v.len()].x * v[i].y)
        .sum();
    0.5 * s.abs()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn pt(x: f64, y: f64) -> Point2D {
        Point2D { x, y }
    }

    fn u_prism() -> Geofence3DPrism {
        let verts = vec![
            pt(0.0, 0.0),
            pt(12.0, 0.0),
            pt(12.0, 10.0),
            pt(8.0, 10.0),
            pt(8.0, 4.0),
            pt(4.0, 4.0),
            pt(4.0, 10.0),
            pt(0.0, 10.0),
        ];
        Geofence3DPrism::new(verts, 10.0, 50.0).unwrap()
    }

    #[test]
    fn slanted_edges_in_polygon_and_prism_queries() {
        use crate::poly_fence::{FenceMode, PolygonFence};
        let triangle = vec![(0., 0.), (8., 0.), (4., 4.)];
        let diamond = vec![(0., 0.), (4., -4.), (8., 0.), (4., 4.)];
        for shape in [triangle, diamond] {
            let vertices: Vec<_> = shape.into_iter().map(|(x, y)| Point2D { x, y }).collect();
            let prism = Geofence3DPrism::new(vertices.clone(), 0., 2.).unwrap();
            let mut fence = PolygonFence {
                vertices,
                mode: FenceMode::KeepIn,
                min_alt: 0.,
                max_alt: 2.,
            };
            // At y=2 the section extends from x=2 to x=6.
            for (x, inside) in [(1., false), (2., true), (5., true), (7., false)] {
                assert_eq!(prism.contains(Vec3::new(x, 2., 1.)), Ok(inside));
                fence.mode = FenceMode::KeepIn;
                assert_eq!(fence.is_allowed(x, 2., 1.), inside);
                fence.mode = FenceMode::KeepOut;
                assert_eq!(fence.is_allowed(x, 2., 1.), !inside);
            }
        }
    }

    #[test]
    fn validation_rejects_invalid_prisms() {
        assert_eq!(
            Geofence3DPrism::new(vec![pt(0.0, 0.0), pt(1.0, 0.0)], 0.0, 10.0),
            Err(Geofence3DPolyError::InsufficientVertices)
        );
        assert_eq!(
            Geofence3DPrism::new(vec![pt(0.0, 0.0), pt(2.0, 0.0), pt(4.0, 0.0)], 0.0, 10.0),
            Err(Geofence3DPolyError::DegeneratePolygon)
        );
        assert_eq!(
            Geofence3DPrism::new(vec![pt(0.0, 0.0), pt(4.0, 0.0), pt(0.0, 4.0)], 20.0, 10.0),
            Err(Geofence3DPolyError::InvalidAltitudeBounds)
        );
        assert_eq!(
            Geofence3DPrism::new(
                vec![pt(f64::NAN, 0.0), pt(4.0, 0.0), pt(0.0, 4.0)],
                0.0,
                10.0
            ),
            Err(Geofence3DPolyError::NonFiniteInput)
        );
    }

    #[test]
    fn concave_u_prism_containment_and_bounds() {
        let p = u_prism();
        assert!(p.contains(Vec3::new(2.0, 7.0, 30.0)).unwrap());
        assert!(p.contains(Vec3::new(10.0, 7.0, 30.0)).unwrap());
        assert!(p.contains(Vec3::new(6.0, 2.0, 10.0)).unwrap());
        assert!(!p.contains(Vec3::new(6.0, 7.0, 30.0)).unwrap());
        assert!(!p.contains(Vec3::new(2.0, 7.0, 5.0)).unwrap());
        assert!(!p.contains(Vec3::new(2.0, 7.0, 55.0)).unwrap());
        assert!(p.contains_2d(4.0, 4.0).unwrap());
        assert_eq!(
            p.contains(Vec3::new(f64::INFINITY, 0.0, 20.0)),
            Err(Geofence3DPolyError::NonFiniteInput)
        );
    }

    #[test]
    fn signed_distance_inside_boundary_and_outside() {
        let p = u_prism();
        assert!((p.signed_distance(Vec3::new(2.0, 7.0, 49.0)).unwrap() + 1.0).abs() < 1e-9);
        assert!((p.signed_distance(Vec3::new(1.5, 7.0, 30.0)).unwrap() + 1.5).abs() < 1e-9);
        assert!(p.signed_distance(Vec3::new(4.0, 7.0, 30.0)).unwrap().abs() < 1e-9);
        assert!((p.signed_distance(Vec3::new(6.0, 7.0, 30.0)).unwrap() - 2.0).abs() < 1e-9);
        assert!((p.signed_distance(Vec3::new(-3.0, 5.0, 54.0)).unwrap() - 5.0).abs() < 1e-9);
    }

    #[test]
    fn push_out_and_pull_in_vectors_resolve_penetration() {
        let p = u_prism();
        let push_wall = p.push_out_vector(Vec3::new(3.5, 7.0, 30.0)).unwrap();
        assert!(
            (push_wall.x - 0.5).abs() < 1e-9
                && push_wall.y.abs() < 1e-9
                && push_wall.z.abs() < 1e-9
        );
        let push_cap = p.push_out_vector(Vec3::new(2.0, 7.0, 49.2)).unwrap();
        assert!((push_cap.z - 0.8).abs() < 1e-9 && push_cap.x.abs() < 1e-9);
        assert_eq!(
            p.push_out_vector(Vec3::new(6.0, 7.0, 30.0)).unwrap(),
            Vec3::default()
        );
        let pull = p.pull_in_vector(Vec3::new(-3.0, 5.0, 54.0)).unwrap();
        assert!((pull.x - 3.0).abs() < 1e-9 && pull.y.abs() < 1e-9 && (pull.z + 4.0).abs() < 1e-9);
        assert_eq!(
            p.pull_in_vector(Vec3::new(2.0, 7.0, 30.0)).unwrap(),
            Vec3::default()
        );
    }
}
