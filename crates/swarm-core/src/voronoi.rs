//! 2D Voronoi spatial partitioning and Lloyd relaxation for swarm coverage.

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Point2D {
    pub x: f64,
    pub y: f64,
}

impl Point2D {
    pub fn new(x: f64, y: f64) -> Self {
        Self { x, y }
    }

    pub fn dist_sq(self, other: Self) -> f64 {
        let dx = self.x - other.x;
        let dy = self.y - other.y;
        dx * dx + dy * dy
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BoundingBox {
    pub min_x: f64,
    pub max_x: f64,
    pub min_y: f64,
    pub max_y: f64,
}

impl BoundingBox {
    pub fn new(min_x: f64, max_x: f64, min_y: f64, max_y: f64) -> Self {
        Self {
            min_x,
            max_x,
            min_y,
            max_y,
        }
    }

    pub fn is_valid(self) -> bool {
        self.min_x.is_finite()
            && self.max_x.is_finite()
            && self.min_y.is_finite()
            && self.max_y.is_finite()
            && self.min_x <= self.max_x
            && self.min_y <= self.max_y
    }

    pub fn clamp(self, p: Point2D) -> Point2D {
        Point2D::new(
            p.x.clamp(self.min_x, self.max_x),
            p.y.clamp(self.min_y, self.max_y),
        )
    }
}

pub fn nearest_site(point: Point2D, sites: &[Point2D]) -> Option<usize> {
    sites
        .iter()
        .enumerate()
        .min_by(|(_, a), (_, b)| point.dist_sq(**a).total_cmp(&point.dist_sq(**b)))
        .map(|(idx, _)| idx)
}

pub fn lloyd_step(sites: &[Point2D], bounds: BoundingBox, grid_res: usize) -> Vec<Point2D> {
    if sites.is_empty() || grid_res == 0 || !bounds.is_valid() {
        return sites.to_vec();
    }
    let mut sum_x = vec![0.0_f64; sites.len()];
    let mut sum_y = vec![0.0_f64; sites.len()];
    let mut counts = vec![0_usize; sites.len()];
    let dx = (bounds.max_x - bounds.min_x) / grid_res as f64;
    let dy = (bounds.max_y - bounds.min_y) / grid_res as f64;

    for ix in 0..grid_res {
        let x = bounds.min_x + (ix as f64 + 0.5) * dx;
        for iy in 0..grid_res {
            let y = bounds.min_y + (iy as f64 + 0.5) * dy;
            if let Some(idx) = nearest_site(Point2D::new(x, y), sites) {
                sum_x[idx] += x;
                sum_y[idx] += y;
                counts[idx] += 1;
            }
        }
    }

    sites
        .iter()
        .enumerate()
        .map(|(i, &orig)| {
            if counts[i] == 0 {
                bounds.clamp(orig)
            } else {
                bounds.clamp(Point2D::new(
                    sum_x[i] / counts[i] as f64,
                    sum_y[i] / counts[i] as f64,
                ))
            }
        })
        .collect()
}

pub fn lloyd_relax(
    initial: &[Point2D],
    bounds: BoundingBox,
    grid_res: usize,
    iterations: usize,
) -> Vec<Point2D> {
    let mut current = initial.to_vec();
    for _ in 0..iterations {
        current = lloyd_step(&current, bounds, grid_res);
    }
    current
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn nearest_site_selects_closest() {
        let sites = vec![Point2D::new(0.0, 0.0), Point2D::new(10.0, 10.0)];
        assert_eq!(nearest_site(Point2D::new(1.0, 1.0), &sites), Some(0));
        assert_eq!(nearest_site(Point2D::new(9.0, 8.0), &sites), Some(1));
        assert_eq!(nearest_site(Point2D::new(0.0, 0.0), &[]), None);
    }

    #[test]
    fn lloyd_relax_spreads_clustered_sites() {
        let bounds = BoundingBox::new(0.0, 10.0, 0.0, 10.0);
        let initial = vec![Point2D::new(1.0, 5.0), Point2D::new(2.0, 5.0)];
        let relaxed = lloyd_relax(&initial, bounds, 20, 10);
        let dist_before = initial[0].dist_sq(initial[1]);
        let dist_after = relaxed[0].dist_sq(relaxed[1]);
        assert!(dist_after > dist_before);
        assert!((relaxed[0].y - 5.0).abs() < 0.5);
        assert!((relaxed[1].y - 5.0).abs() < 0.5);
    }

    #[test]
    fn lloyd_step_handles_empty_and_zero_res() {
        let bounds = BoundingBox::new(0.0, 10.0, 0.0, 10.0);
        assert!(lloyd_step(&[], bounds, 10).is_empty());
        let sites = vec![Point2D::new(3.0, 4.0)];
        assert_eq!(lloyd_step(&sites, bounds, 0), sites);
    }

    #[test]
    fn lloyd_handles_inverted_and_nan_bounds_without_panicking() {
        let sites = vec![Point2D::new(1.0, 1.0), Point2D::new(2.0, 2.0)];
        let inverted_y = BoundingBox::new(0.0, 0.0, 100.0, 50.0);
        assert_eq!(lloyd_step(&sites, inverted_y, 10), sites);

        let inverted_x = BoundingBox::new(10.0, 0.0, 0.0, 10.0);
        assert_eq!(lloyd_step(&sites[..1], inverted_x, 4), sites[..1]);

        let nan_bounds = BoundingBox::new(0.0, f64::NAN, 0.0, 10.0);
        assert_eq!(lloyd_relax(&sites[..1], nan_bounds, 4, 1), sites[..1]);

        let inf_bounds = BoundingBox::new(0.0, f64::INFINITY, 0.0, 10.0);
        assert_eq!(lloyd_step(&sites[..1], inf_bounds, 4), sites[..1]);
    }
}
