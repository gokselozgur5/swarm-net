use crate::vec3::Vec3;

/// Supported geometric swarm formation topologies.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FormationKind {
    Line,
    Vee,
    Grid,
    Ring,
}

/// Generate centered 3D formation offsets for `count` agents with `spacing`.
pub fn generate_formation(kind: FormationKind, count: usize, spacing: f64) -> Vec<Vec3> {
    if count == 0 {
        return Vec::new();
    }
    match kind {
        FormationKind::Line => generate_line(count, spacing),
        FormationKind::Vee => generate_vee(count, spacing),
        FormationKind::Grid => generate_grid(count, spacing),
        FormationKind::Ring => generate_ring(count, spacing),
    }
}
