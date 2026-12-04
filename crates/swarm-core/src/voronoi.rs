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
