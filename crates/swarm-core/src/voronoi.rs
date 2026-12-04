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
        Self { min_x, max_x, min_y, max_y }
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
        .min_by(|(_, a), (_, b)| {
            point.dist_sq(**a).total_cmp(&point.dist_sq(**b))
        })
        .map(|(idx, _)| idx)
}

pub fn lloyd_step(sites: &[Point2D], bounds: BoundingBox, grid_res: usize) -> Vec<Point2D> {
    if sites.is_empty() || grid_res == 0 {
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
