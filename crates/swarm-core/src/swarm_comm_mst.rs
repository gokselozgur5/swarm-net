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
