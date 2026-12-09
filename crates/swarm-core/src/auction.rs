use std::collections::HashSet;

/// Single agent bid for a task.
#[derive(Debug, Clone, Copy)]
pub struct Bid {
    pub agent_id: u32,
    pub task_id: u32,
    pub score: f64,
}

/// Resulting assignment of an agent to a task.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TaskAssignment {
    pub agent_id: u32,
    pub task_id: u32,
}

/// Greedy highest-score auction solver ensuring 1-to-1 agent-task matching.
pub fn assign_tasks(bids: &[Bid]) -> Vec<TaskAssignment> {
    let mut sorted: Vec<Bid> = bids
        .iter()
        .copied()
        .filter(|b| b.score.is_finite())
        .collect();
    sorted.sort_by(|a, b| b.score.total_cmp(&a.score));
    let mut used_agents = HashSet::new();
    let mut used_tasks = HashSet::new();
    let mut out = Vec::new();
    for b in sorted {
        if !used_agents.contains(&b.agent_id) && !used_tasks.contains(&b.task_id) {
            used_agents.insert(b.agent_id);
            used_tasks.insert(b.task_id);
            out.push(TaskAssignment {
                agent_id: b.agent_id,
                task_id: b.task_id,
            });
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::{assign_tasks, Bid, TaskAssignment};

    #[test]
    fn greedy_auction_picks_disjoint_max_bids() {
        let bids = [
            Bid {
                agent_id: 1,
                task_id: 10,
                score: 0.9,
            },
            Bid {
                agent_id: 1,
                task_id: 20,
                score: 0.5,
            },
            Bid {
                agent_id: 2,
                task_id: 10,
                score: 0.8,
            },
            Bid {
                agent_id: 2,
                task_id: 20,
                score: 0.7,
            },
        ];
        let res = assign_tasks(&bids);
        assert_eq!(
            res,
            vec![
                TaskAssignment {
                    agent_id: 1,
                    task_id: 10
                },
                TaskAssignment {
                    agent_id: 2,
                    task_id: 20
                },
            ]
        );
    }

    #[test]
    fn assign_tasks_ignores_non_finite_bids() {
        let bids = [
            Bid {
                agent_id: 1,
                task_id: 10,
                score: 0.9,
            },
            Bid {
                agent_id: 2,
                task_id: 10,
                score: f64::NAN,
            },
            Bid {
                agent_id: 2,
                task_id: 20,
                score: 0.5,
            },
            Bid {
                agent_id: 3,
                task_id: 30,
                score: -f64::NAN,
            },
            Bid {
                agent_id: 4,
                task_id: 40,
                score: f64::INFINITY,
            },
            Bid {
                agent_id: 5,
                task_id: 50,
                score: f64::NEG_INFINITY,
            },
        ];
        let res = assign_tasks(&bids);
        assert_eq!(
            res,
            vec![
                TaskAssignment {
                    agent_id: 1,
                    task_id: 10
                },
                TaskAssignment {
                    agent_id: 2,
                    task_id: 20
                },
            ]
        );
    }
}
