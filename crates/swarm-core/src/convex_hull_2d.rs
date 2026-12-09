//! 2D Andrew monotone-chain convex hull, shoelace area, and perimeter calculator.

use std::fmt;

/// A 2D point in Cartesian coordinates.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Point2D {
    pub x: f64,
    pub y: f64,
}

/// Result of a 2D convex hull computation.
#[derive(Debug, Clone, PartialEq)]
pub struct ConvexHullResult {
    /// Hull vertices in counter-clockwise order.
    pub vertices: Vec<Point2D>,
    /// Enclosed polygon area via the shoelace formula.
    pub area: f64,
    /// Total boundary perimeter of the convex hull.
    pub perimeter: f64,
}

/// Errors returned when computing a 2D convex hull.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ConvexHullError {
    EmptyInput,
    NonFiniteCoordinate,
}

impl fmt::Display for ConvexHullError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::EmptyInput => write!(f, "input point slice must not be empty"),
            Self::NonFiniteCoordinate => write!(f, "all point coordinates must be finite"),
        }
    }
}

impl std::error::Error for ConvexHullError {}

/// Validates that the input slice is non-empty and contains only finite coordinates.
pub fn validate_points(points: &[Point2D]) -> Result<(), ConvexHullError> {
    if points.is_empty() {
        return Err(ConvexHullError::EmptyInput);
    }
    if points.iter().any(|p| !p.x.is_finite() || !p.y.is_finite()) {
        return Err(ConvexHullError::NonFiniteCoordinate);
    }
    Ok(())
}

fn cross_product(o: Point2D, a: Point2D, b: Point2D) -> f64 {
    (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x)
}

fn distance(a: Point2D, b: Point2D) -> f64 {
    (a.x - b.x).hypot(a.y - b.y)
}

fn shoelace_area(vertices: &[Point2D]) -> f64 {
    if vertices.len() < 3 {
        return 0.0;
    }
    let n = vertices.len();
    let sum: f64 = (0..n)
        .map(|i| {
            let j = (i + 1) % n;
            vertices[i].x * vertices[j].y - vertices[j].x * vertices[i].y
        })
        .sum();
    0.5 * sum.abs()
}

fn polygon_perimeter(vertices: &[Point2D]) -> f64 {
    match vertices.len() {
        0 | 1 => 0.0,
        2 => 2.0 * distance(vertices[0], vertices[1]),
        n => (0..n)
            .map(|i| distance(vertices[i], vertices[(i + 1) % n]))
            .sum(),
    }
}

/// Computes the 2D convex hull using Andrew's monotone-chain algorithm.
pub fn convex_hull_2d(points: &[Point2D]) -> Result<ConvexHullResult, ConvexHullError> {
    validate_points(points)?;
    let mut sorted = points.to_vec();
    sorted.sort_by(|a, b| a.x.total_cmp(&b.x).then_with(|| a.y.total_cmp(&b.y)));
    sorted.dedup();
    if sorted.len() <= 2 {
        let perimeter = polygon_perimeter(&sorted);
        return Ok(ConvexHullResult {
            vertices: sorted,
            area: 0.0,
            perimeter,
        });
    }
    let mut hull: Vec<Point2D> = Vec::with_capacity(sorted.len() * 2);
    for &p in &sorted {
        while hull.len() >= 2 && cross_product(hull[hull.len() - 2], hull[hull.len() - 1], p) <= 0.0
        {
            hull.pop();
        }
        hull.push(p);
    }
    let lower_len = hull.len() + 1;
    for &p in sorted.iter().rev().skip(1) {
        while hull.len() >= lower_len
            && cross_product(hull[hull.len() - 2], hull[hull.len() - 1], p) <= 0.0
        {
            hull.pop();
        }
        hull.push(p);
    }
    hull.pop();
    let area = shoelace_area(&hull);
    let perimeter = polygon_perimeter(&hull);
    Ok(ConvexHullResult {
        vertices: hull,
        area,
        perimeter,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn pt(x: f64, y: f64) -> Point2D {
        Point2D { x, y }
    }

    #[test]
    fn rejects_empty_and_non_finite() {
        assert_eq!(convex_hull_2d(&[]), Err(ConvexHullError::EmptyInput));
        assert_eq!(
            convex_hull_2d(&[pt(f64::NAN, 0.0)]),
            Err(ConvexHullError::NonFiniteCoordinate)
        );
        assert_eq!(
            convex_hull_2d(&[pt(0.0, f64::INFINITY)]),
            Err(ConvexHullError::NonFiniteCoordinate)
        );
    }

    #[test]
    fn handles_degenerate_inputs() {
        let single = convex_hull_2d(&[pt(1.0, 2.0)]).unwrap();
        assert_eq!(single.vertices.len(), 1);
        assert_eq!(single.area, 0.0);
        assert_eq!(single.perimeter, 0.0);

        let two = convex_hull_2d(&[pt(0.0, 0.0), pt(3.0, 4.0)]).unwrap();
        assert_eq!(two.vertices.len(), 2);
        assert_eq!(two.area, 0.0);
        assert!((two.perimeter - 10.0).abs() < 1e-12);

        let col = convex_hull_2d(&[pt(0.0, 0.0), pt(1.0, 1.0), pt(2.0, 2.0)]).unwrap();
        assert_eq!(col.vertices, vec![pt(0.0, 0.0), pt(2.0, 2.0)]);
        assert_eq!(col.area, 0.0);
    }

    #[test]
    fn computes_square_with_interior_and_duplicates() {
        let pts = vec![
            pt(0.0, 0.0),
            pt(2.0, 0.0),
            pt(2.0, 2.0),
            pt(0.0, 2.0),
            pt(1.0, 1.0),
            pt(0.5, 1.5),
            pt(0.0, 0.0),
        ];
        let res = convex_hull_2d(&pts).unwrap();
        assert_eq!(
            res.vertices,
            vec![pt(0.0, 0.0), pt(2.0, 0.0), pt(2.0, 2.0), pt(0.0, 2.0)]
        );
        assert!((res.area - 4.0).abs() < 1e-12);
        assert!((res.perimeter - 8.0).abs() < 1e-12);
    }
}
