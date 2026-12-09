//! Deterministic 2D grid A* path planner for swarm navigation.

use std::cmp::Ordering;
use std::collections::{BinaryHeap, HashMap, HashSet};

/// Discrete 2D grid coordinate.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct GridCell {
    pub x: i32,
    pub y: i32,
}

impl GridCell {
    /// Creates a new grid cell.
    pub fn new(x: i32, y: i32) -> Self {
        Self { x, y }
    }
}

/// Bounded 2D occupancy grid.
#[derive(Debug, Clone)]
pub struct GridMap {
    pub width: i32,
    pub height: i32,
    obstacles: HashSet<GridCell>,
}

impl GridMap {
    /// Creates a new grid map with the given dimensions.
    pub fn new(width: i32, height: i32) -> Self {
        Self {
            width,
            height,
            obstacles: HashSet::new(),
        }
    }

    /// Marks a cell as blocked.
    pub fn set_obstacle(&mut self, cell: GridCell) {
        self.obstacles.insert(cell);
    }

    /// Returns true if the cell is within bounds and not blocked.
    pub fn is_walkable(&self, cell: GridCell) -> bool {
        cell.x >= 0
            && cell.y >= 0
            && cell.x < self.width
            && cell.y < self.height
            && !self.obstacles.contains(&cell)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct OpenNode {
    cell: GridCell,
    f_cost: i64,
    g_cost: i64,
}

impl Ord for OpenNode {
    fn cmp(&self, other: &Self) -> Ordering {
        other
            .f_cost
            .cmp(&self.f_cost)
            .then_with(|| other.g_cost.cmp(&self.g_cost))
    }
}

impl PartialOrd for OpenNode {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

fn octile_heuristic(a: GridCell, b: GridCell) -> i64 {
    let dx = (a.x as i64 - b.x as i64).abs();
    let dy = (a.y as i64 - b.y as i64).abs();
    let (min_d, max_d) = if dx < dy { (dx, dy) } else { (dy, dx) };
    14 * min_d + 10 * (max_d - min_d)
}

fn reconstruct_path(came_from: &HashMap<GridCell, GridCell>, mut cur: GridCell) -> Vec<GridCell> {
    let mut path = vec![cur];
    while let Some(&prev) = came_from.get(&cur) {
        cur = prev;
        path.push(cur);
    }
    path.reverse();
    path
}

/// Computes a shortest 8-connected path from `start` to `goal` on `grid`.
pub fn plan_path(grid: &GridMap, start: GridCell, goal: GridCell) -> Option<Vec<GridCell>> {
    if !grid.is_walkable(start) || !grid.is_walkable(goal) {
        return None;
    }
    let mut open = BinaryHeap::new();
    let mut came_from: HashMap<GridCell, GridCell> = HashMap::new();
    let mut g_score: HashMap<GridCell, i64> = HashMap::from([(start, 0)]);
    open.push(OpenNode {
        cell: start,
        f_cost: octile_heuristic(start, goal),
        g_cost: 0,
    });
    while let Some(current) = open.pop() {
        if current.cell == goal {
            return Some(reconstruct_path(&came_from, goal));
        }
        if current.g_cost > *g_score.get(&current.cell).unwrap_or(&i64::MAX) {
            continue;
        }
        for (dx, dy, step_cost) in [
            (1, 0, 10),
            (-1, 0, 10),
            (0, 1, 10),
            (0, -1, 10),
            (1, 1, 14),
            (1, -1, 14),
            (-1, 1, 14),
            (-1, -1, 14),
        ] {
            let next = GridCell::new(current.cell.x + dx, current.cell.y + dy);
            if !grid.is_walkable(next) {
                continue;
            }
            if dx != 0
                && dy != 0
                && (!grid.is_walkable(GridCell::new(current.cell.x + dx, current.cell.y))
                    || !grid.is_walkable(GridCell::new(current.cell.x, current.cell.y + dy)))
            {
                continue;
            }
            let tentative_g = current.g_cost + step_cost;
            if tentative_g < *g_score.get(&next).unwrap_or(&i64::MAX) {
                came_from.insert(next, current.cell);
                g_score.insert(next, tentative_g);
                let f_cost = tentative_g + octile_heuristic(next, goal);
                open.push(OpenNode {
                    cell: next,
                    f_cost,
                    g_cost: tentative_g,
                });
            }
        }
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_straight_and_diagonal_path() {
        let grid = GridMap::new(5, 5);
        let path = plan_path(&grid, GridCell::new(0, 0), GridCell::new(3, 3)).unwrap();
        assert_eq!(path.first(), Some(&GridCell::new(0, 0)));
        assert_eq!(path.last(), Some(&GridCell::new(3, 3)));
        assert_eq!(path.len(), 4);
    }

    #[test]
    fn test_avoids_obstacle_wall() {
        let mut grid = GridMap::new(5, 5);
        for y in 0..4 {
            grid.set_obstacle(GridCell::new(2, y));
        }
        let path = plan_path(&grid, GridCell::new(0, 0), GridCell::new(4, 0)).unwrap();
        assert!(path.iter().all(|c| c.x != 2 || c.y == 4));
        assert_eq!(path.last(), Some(&GridCell::new(4, 0)));
    }

    #[test]
    fn test_unreachable_returns_none() {
        let mut grid = GridMap::new(4, 4);
        for y in 0..4 {
            grid.set_obstacle(GridCell::new(2, y));
        }
        assert!(plan_path(&grid, GridCell::new(0, 0), GridCell::new(3, 3)).is_none());
        assert!(plan_path(&grid, GridCell::new(-1, 0), GridCell::new(1, 1)).is_none());
    }

    #[test]
    fn test_blocks_diagonal_corner_cutting_and_squeezing() {
        let mut grid_2x2 = GridMap::new(2, 2);
        grid_2x2.set_obstacle(GridCell::new(1, 0));
        grid_2x2.set_obstacle(GridCell::new(0, 1));
        assert!(plan_path(&grid_2x2, GridCell::new(0, 0), GridCell::new(1, 1)).is_none());

        let mut grid_wall = GridMap::new(5, 5);
        for (x, y) in [(0, 4), (1, 3), (2, 2), (3, 1), (4, 0)] {
            grid_wall.set_obstacle(GridCell::new(x, y));
        }
        assert!(plan_path(&grid_wall, GridCell::new(0, 0), GridCell::new(4, 4)).is_none());

        let mut grid_ring = GridMap::new(9, 9);
        for (x, y) in [
            (4, 6),
            (5, 5),
            (6, 4),
            (5, 3),
            (4, 2),
            (3, 3),
            (2, 4),
            (3, 5),
        ] {
            grid_ring.set_obstacle(GridCell::new(x, y));
        }
        assert!(plan_path(&grid_ring, GridCell::new(4, 4), GridCell::new(0, 0)).is_none());

        let mut grid_corner = GridMap::new(3, 3);
        grid_corner.set_obstacle(GridCell::new(1, 0));
        let path = plan_path(&grid_corner, GridCell::new(0, 0), GridCell::new(1, 1)).unwrap();
        assert_eq!(
            path,
            vec![
                GridCell::new(0, 0),
                GridCell::new(0, 1),
                GridCell::new(1, 1)
            ]
        );
    }

    #[test]
    fn test_large_grid_coordinates_do_not_overflow() {
        let h = octile_heuristic(GridCell::new(0, 0), GridCell::new(250_000_000, 0));
        assert_eq!(i64::from(h), 2_500_000_000);
    }
}
