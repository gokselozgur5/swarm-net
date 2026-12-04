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
    f_cost: i32,
    g_cost: i32,
}

impl Ord for OpenNode {
    fn cmp(&self, other: &Self) -> Ordering {
        other.f_cost.cmp(&self.f_cost).then_with(|| other.g_cost.cmp(&self.g_cost))
    }
}

impl PartialOrd for OpenNode {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

fn octile_heuristic(a: GridCell, b: GridCell) -> i32 {
    let dx = (a.x - b.x).abs();
    let dy = (a.y - b.y).abs();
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
