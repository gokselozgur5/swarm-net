//! Kruskal Minimum Spanning Tree radio backbone builder over 3D UAV positions.

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MstEdge {
    pub u: usize,
    pub v: usize,
    pub distance_m: f64,
}

#[derive(Debug, Clone, PartialEq)]
pub struct MstTopology {
    pub edges: Vec<MstEdge>,
    pub total_weight_m: f64,
    pub component_count: usize,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MstError {
    InvalidMaxRange,
    NonFinitePosition(usize),
}

fn validate_inputs(positions: &[[f64; 3]], max_range_m: f64) -> Result<(), MstError> {
    if !max_range_m.is_finite() || max_range_m <= 0.0 {
        return Err(MstError::InvalidMaxRange);
    }
    for (idx, pos) in positions.iter().enumerate() {
        if !pos.iter().all(|v| v.is_finite()) {
            return Err(MstError::NonFinitePosition(idx));
        }
    }
    Ok(())
}

struct Dsu {
    parent: Vec<usize>,
    rank: Vec<u8>,
}

impl Dsu {
    fn new(n: usize) -> Self {
        Self { parent: (0..n).collect(), rank: vec![0; n] }
    }

    fn find(&mut self, mut x: usize) -> usize {
        while self.parent[x] != x {
            self.parent[x] = self.parent[self.parent[x]];
            x = self.parent[x];
        }
        x
    }

    fn union(&mut self, a: usize, b: usize) -> bool {
        let (ra, rb) = (self.find(a), self.find(b));
        if ra == rb {
            return false;
        }
        if self.rank[ra] < self.rank[rb] {
            self.parent[ra] = rb;
        } else if self.rank[ra] > self.rank[rb] {
            self.parent[rb] = ra;
        } else {
            self.parent[rb] = ra;
            self.rank[ra] += 1;
        }
        true
    }
}

pub fn build_mst(positions: &[[f64; 3]], max_range_m: f64) -> Result<MstTopology, MstError> {
    validate_inputs(positions, max_range_m)?;
    let n = positions.len();
    if n == 0 {
        return Ok(MstTopology { edges: Vec::new(), total_weight_m: 0.0, component_count: 0 });
    }
    let mut candidates = Vec::new();
    for i in 0..n {
        for j in (i + 1)..n {
            let dx = positions[i][0] - positions[j][0];
            let dy = positions[i][1] - positions[j][1];
            let dz = positions[i][2] - positions[j][2];
            let dist = (dx * dx + dy * dy + dz * dz).sqrt();
            if dist <= max_range_m {
                candidates.push(MstEdge { u: i, v: j, distance_m: dist });
            }
        }
    }
    candidates.sort_by(|a, b| a.distance_m.total_cmp(&b.distance_m).then(a.u.cmp(&b.u)).then(a.v.cmp(&b.v)));
    let mut dsu = Dsu::new(n);
    let mut edges = Vec::new();
    let mut total_weight_m = 0.0;
    for edge in candidates {
        if dsu.union(edge.u, edge.v) {
            total_weight_m += edge.distance_m;
            edges.push(edge);
        }
    }
    let component_count = n - edges.len();
    Ok(MstTopology { edges, total_weight_m, component_count })
}
