//! Dynamic formation morphing and minimum-cost role reassignment.

use crate::formation::{generate_formation, FormationKind};
use crate::hungarian::solve_hungarian;
use crate::vec3::Vec3;

/// Errors returned by formation morph planning and transition steps.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FormationMorphError {
    InvalidConfig,
    InvalidState,
    CorridorTooNarrow,
}

/// Lateral corridor width and spacing limits for adaptive morphing.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CorridorConstraint {
    pub max_width: f64,
    pub min_spacing: f64,
    pub allow_column_morph: bool,
}

/// Configuration for formation slot generation and morph transitions.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MorphConfig {
    pub base_spacing: f64,
    pub transition_speed_mps: f64,
    pub arrival_tolerance_m: f64,
}

impl Default for MorphConfig {
    fn default() -> Self {
        Self {
            base_spacing: 5.0,
            transition_speed_mps: 8.0,
            arrival_tolerance_m: 0.25,
        }
    }
}

/// Agent identifier and current 3D position.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MorphAgent {
    pub id: u32,
    pub position: Vec3,
}

/// Optimal pairing between an agent and a target formation slot.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RoleAssignment {
    pub agent_id: u32,
    pub slot_index: usize,
    pub target: Vec3,
    pub distance: f64,
}

fn is_finite_vec(v: Vec3) -> bool {
    v.x.is_finite() && v.y.is_finite() && v.z.is_finite()
}

fn validate_config(cfg: &MorphConfig) -> Result<(), FormationMorphError> {
    let ok = cfg.base_spacing.is_finite()
        && cfg.base_spacing > 0.0
        && cfg.transition_speed_mps.is_finite()
        && cfg.transition_speed_mps > 0.0
        && cfg.arrival_tolerance_m.is_finite()
        && cfg.arrival_tolerance_m >= 0.0;
    if ok {
        Ok(())
    } else {
        Err(FormationMorphError::InvalidConfig)
    }
}

fn lateral_span(slots: &[Vec3]) -> f64 {
    let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
    for s in slots {
        lo = lo.min(s.y);
        hi = hi.max(s.y);
    }
    if slots.is_empty() {
        0.0
    } else {
        hi - lo
    }
}

/// Generates formation slots adapted to `count` agents and optional lateral `corridor`.
pub fn adapt_formation_slots(
    kind: FormationKind,
    count: usize,
    center: Vec3,
    corridor: Option<CorridorConstraint>,
    cfg: &MorphConfig,
) -> Result<(FormationKind, f64, Vec<Vec3>), FormationMorphError> {
    validate_config(cfg)?;
    if !is_finite_vec(center) {
        return Err(FormationMorphError::InvalidState);
    }
    let (mut eff_kind, mut eff_spacing) = (kind, cfg.base_spacing);
    let mut slots = generate_formation(kind, count, eff_spacing);
    if let Some(c) = corridor {
        if !c.max_width.is_finite()
            || c.max_width <= 0.0
            || !c.min_spacing.is_finite()
            || c.min_spacing <= 0.0
        {
            return Err(FormationMorphError::InvalidConfig);
        }
        let span = lateral_span(&slots);
        if span > c.max_width && span > 1e-9 {
            let scaled = cfg.base_spacing * (c.max_width / span);
            if scaled >= c.min_spacing {
                eff_spacing = scaled;
            } else if c.allow_column_morph {
                eff_kind = FormationKind::Line;
                eff_spacing = c.min_spacing;
            } else {
                return Err(FormationMorphError::CorridorTooNarrow);
            }
            slots = generate_formation(eff_kind, count, eff_spacing);
        }
    }
    Ok((
        eff_kind,
        eff_spacing,
        slots.into_iter().map(|s| s.add(center)).collect(),
    ))
}

/// Complete morphed formation plan with slot positions and role pairings.
#[derive(Debug, Clone, PartialEq)]
pub struct MorphPlan {
    pub target_kind: FormationKind,
    pub effective_spacing: f64,
    pub slots: Vec<Vec3>,
    pub assignments: Vec<RoleAssignment>,
    pub total_cost: f64,
}

fn validate_agents(agents: &[MorphAgent]) -> Result<(), FormationMorphError> {
    for (i, a) in agents.iter().enumerate() {
        if !is_finite_vec(a.position) || agents[..i].iter().any(|p| p.id == a.id) {
            return Err(FormationMorphError::InvalidState);
        }
    }
    Ok(())
}

/// Plans a morphed formation and computes minimum-cost agent-to-slot assignments.
pub fn plan_formation_morph(
    agents: &[MorphAgent],
    kind: FormationKind,
    center: Vec3,
    corridor: Option<CorridorConstraint>,
    cfg: &MorphConfig,
) -> Result<MorphPlan, FormationMorphError> {
    validate_agents(agents)?;
    let (target_kind, effective_spacing, slots) =
        adapt_formation_slots(kind, agents.len(), center, corridor, cfg)?;
    if agents.is_empty() {
        return Ok(MorphPlan {
            target_kind,
            effective_spacing,
            slots,
            assignments: Vec::new(),
            total_cost: 0.0,
        });
    }
    let costs: Vec<Vec<f64>> = agents
        .iter()
        .map(|a| slots.iter().map(|s| a.position.sub(*s).norm()).collect())
        .collect();
    let solved = solve_hungarian(&costs).map_err(|_| FormationMorphError::InvalidState)?;
    let assignments = solved
        .assignments
        .into_iter()
        .map(|(ai, si)| RoleAssignment {
            agent_id: agents[ai].id,
            slot_index: si,
            target: slots[si],
            distance: costs[ai][si],
        })
        .collect();
    Ok(MorphPlan {
        target_kind,
        effective_spacing,
        slots,
        assignments,
        total_cost: solved.total_cost,
    })
}

/// Advances `agents` one kinematic step of `dt_s` seconds toward their assigned morph slots.
pub fn step_morph_transition(
    agents: &[MorphAgent],
    plan: &MorphPlan,
    dt_s: f64,
    cfg: &MorphConfig,
) -> Result<(Vec<MorphAgent>, bool), FormationMorphError> {
    validate_config(cfg)?;
    validate_agents(agents)?;
    if !dt_s.is_finite() || dt_s <= 0.0 {
        return Err(FormationMorphError::InvalidConfig);
    }
    if plan.assignments.len() != agents.len() {
        return Err(FormationMorphError::InvalidState);
    }
    let max_step = cfg.transition_speed_mps * dt_s;
    let mut converged = true;
    let mut next = Vec::with_capacity(agents.len());
    for agent in agents {
        let role = plan
            .assignments
            .iter()
            .find(|r| r.agent_id == agent.id)
            .ok_or(FormationMorphError::InvalidState)?;
        let delta = role.target.sub(agent.position);
        let dist = delta.norm();
        let pos = if dist <= max_step || dist <= 1e-12 {
            role.target
        } else {
            agent.position.add(delta.scale(max_step / dist))
        };
        if pos.sub(role.target).norm() > cfg.arrival_tolerance_m {
            converged = false;
        }
        next.push(MorphAgent {
            id: agent.id,
            position: pos,
        });
    }
    Ok((next, converged))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn minimum_cost_avoids_crossings() {
        let cfg = MorphConfig {
            base_spacing: 4.0,
            ..MorphConfig::default()
        };
        let agents = vec![
            MorphAgent {
                id: 10,
                position: Vec3::new(4.0, 0.0, 0.0),
            },
            MorphAgent {
                id: 20,
                position: Vec3::new(-4.0, 0.0, 0.0),
            },
            MorphAgent {
                id: 30,
                position: Vec3::new(0.0, 0.0, 0.0),
            },
        ];
        let plan = plan_formation_morph(&agents, FormationKind::Line, Vec3::default(), None, &cfg)
            .unwrap();
        assert_eq!(plan.slots.len(), 3);
        assert!(plan.total_cost < 1e-9);
        let a20 = plan.assignments.iter().find(|a| a.agent_id == 20).unwrap();
        assert_eq!(a20.target, Vec3::new(-4.0, 0.0, 0.0));
    }

    #[test]
    fn recomputes_slots_on_agent_join_and_drop() {
        let cfg = MorphConfig::default();
        let base = vec![
            MorphAgent {
                id: 1,
                position: Vec3::new(0.0, 0.0, 0.0),
            },
            MorphAgent {
                id: 2,
                position: Vec3::new(-5.0, 5.0, 0.0),
            },
            MorphAgent {
                id: 3,
                position: Vec3::new(-5.0, -5.0, 0.0),
            },
        ];
        let mut joined = base.clone();
        joined.push(MorphAgent {
            id: 4,
            position: Vec3::new(-10.0, 10.0, 0.0),
        });
        let p_join =
            plan_formation_morph(&joined, FormationKind::Vee, Vec3::default(), None, &cfg).unwrap();
        assert_eq!(p_join.slots.len(), 4);
        assert_eq!(p_join.assignments.len(), 4);

        let dropped = &base[..2];
        let p_drop = plan_formation_morph(
            dropped,
            FormationKind::Ring,
            Vec3::new(10.0, 0.0, 0.0),
            None,
            &cfg,
        )
        .unwrap();
        assert_eq!(p_drop.slots.len(), 2);
        assert_eq!(p_drop.assignments.len(), 2);
    }

    #[test]
    fn corridor_narrowing_scales_and_morphs_to_column() {
        let cfg = MorphConfig {
            base_spacing: 5.0,
            ..MorphConfig::default()
        };
        let agents = vec![
            MorphAgent {
                id: 1,
                position: Vec3::default(),
            },
            MorphAgent {
                id: 2,
                position: Vec3::new(-5.0, 5.0, 0.0),
            },
            MorphAgent {
                id: 3,
                position: Vec3::new(-5.0, -5.0, 0.0),
            },
        ];
        let tight = CorridorConstraint {
            max_width: 6.0,
            min_spacing: 2.5,
            allow_column_morph: false,
        };
        let scaled = plan_formation_morph(
            &agents,
            FormationKind::Vee,
            Vec3::default(),
            Some(tight),
            &cfg,
        )
        .unwrap();
        assert_eq!(scaled.target_kind, FormationKind::Vee);
        assert!((scaled.effective_spacing - 3.0).abs() < 1e-9);

        let narrower = CorridorConstraint {
            max_width: 3.0,
            min_spacing: 2.5,
            allow_column_morph: true,
        };
        let col = plan_formation_morph(
            &agents,
            FormationKind::Vee,
            Vec3::default(),
            Some(narrower),
            &cfg,
        )
        .unwrap();
        assert_eq!(col.target_kind, FormationKind::Line);
        assert!((col.effective_spacing - 2.5).abs() < 1e-9);

        let blocked = CorridorConstraint {
            allow_column_morph: false,
            ..narrower
        };
        assert_eq!(
            plan_formation_morph(
                &agents,
                FormationKind::Vee,
                Vec3::default(),
                Some(blocked),
                &cfg
            ),
            Err(FormationMorphError::CorridorTooNarrow)
        );
    }

    #[test]
    fn transition_steps_converge_and_reject_invalid_inputs() {
        let cfg = MorphConfig {
            base_spacing: 4.0,
            transition_speed_mps: 2.0,
            arrival_tolerance_m: 0.1,
        };
        let mut agents = vec![
            MorphAgent {
                id: 1,
                position: Vec3::new(0.0, 4.0, 0.0),
            },
            MorphAgent {
                id: 2,
                position: Vec3::new(0.0, -4.0, 0.0),
            },
        ];
        let plan = plan_formation_morph(&agents, FormationKind::Line, Vec3::default(), None, &cfg)
            .unwrap();
        let mut done = false;
        for _ in 0..3 {
            let (next, c) = step_morph_transition(&agents, &plan, 1.0, &cfg).unwrap();
            agents = next;
            done = c;
        }
        assert!(done);
        assert_eq!(
            step_morph_transition(&agents, &plan, 0.0, &cfg),
            Err(FormationMorphError::InvalidConfig)
        );
        let dup = vec![agents[0], agents[0]];
        assert_eq!(
            plan_formation_morph(&dup, FormationKind::Line, Vec3::default(), None, &cfg),
            Err(FormationMorphError::InvalidState)
        );
    }
}
