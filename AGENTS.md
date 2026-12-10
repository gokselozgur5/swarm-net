# AGENTS.md — Model-Based Issue-Driven Atomic Swarm Development

This playbook defines the repository architecture and execution workflow for any autonomous coding agent (Grok, Claude, Codex, or Gemini) operating in `swarm-net`.

Follow every rule here verbatim so parallel workers produce deterministic, conflict-free, dual-language modules.

## 1. Repository Architecture & Dual-Language Parity

Every autonomy, control, DSP, and communications module is implemented in both Rust and Python with identical math, edge-case guards, and unit-test coverage.

| Layer | Path Pattern | Notes |
| --- | --- | --- |
| Rust core | `crates/swarm-core/src/<module>.rs` | Exported alphabetically in `crates/swarm-core/src/lib.rs` |
| Python mirror | `swarm_net/<module>.py` | Identical formulas, types, and NaN/Inf/bounds guards |
| Python tests | `tests/test_<module>.py` | Mirrors Rust unit tests and deterministic vectors |

## 2. Model-Based Centerless Development (1 Task = 1 Model = 1 Ephemeral Agent)

Every feature is decomposed top-down from a Parent Model issue into isolated Submodel issues with explicit input/output port contracts (see Parent `#2295` -> Submodels `#2296` `patrol_battery_gate` and `#2297` `patrol_sector_scorer`).

Each submodel is a self-contained black box with fixed port types, exact formulas, exact error guards, and deterministic test vectors.

Write submodel issues to be 100% self-contained and foolproof so a fast worker agent only needs `gh issue view <id>` to implement the module verbatim with zero ambiguity.

Once all submodels merge, a Parent Composer issue wires their ports together with integration tests.

## 3. Build-Time 4-Question Quality Gate

Apply these four checks while writing every block, not only in post-hoc review:

1. Does the implementation match the port specification exactly?
2. Is it computationally efficient (no unnecessary allocations or `O(N^2)` traps)?
3. Can the logic or API be cleaner and simpler?
4. Are all edge cases handled (`NaN`, `Inf`, empty slices, zero/negative denominators, ties, overflow)?

## 4. Git, Worktree, and Shared-Cache Execution Rules

Follow the strict `1 Issue = 1 PR` lifecycle from `origin/main`:

| Step | Command / Standard |
| --- | --- |
| Worktree | `git worktree add /tmp/wt/personal/swarm-net/<slug> origin/main` |
| Commit slicing | 4 to 6 micro-atomic SOLID commits (`<=50` lines target, `<=150` hard cap) |
| Standard 5-commit slice | (1) Rust types + guards + `lib.rs` export, (2) Rust core logic, (3) Rust unit tests, (4) Python implementation, (5) Python unit tests |
| Shared Cargo target | `CARGO_TARGET_DIR=/tmp/swarm-cargo-target cargo test` (never leave per-worktree `target/` folders on disk) |
| Pre-push checks | `CARGO_TARGET_DIR=/tmp/swarm-cargo-target cargo test`, `cargo fmt --check`, and `pytest tests/test_<module>.py` |
| PR & Merge | Open PR with `Closes #<id>` and merge via `gh pr merge <pr> --rebase --delete-branch` once CI is green |

All code, comments, commit messages, issues, and PRs must be 100% English with zero emojis.

## 5. Pipelined Zero-Idle Ephemeral Execution

Keep workers single-purpose and ephemeral: terminate each worker immediately after its PR merges and spawn a fresh worker for the next atomic submodel issue so context never bloats.

If `crates/swarm-core/src/lib.rs` has a merge conflict after parallel merges, rebase onto `origin/main`, keep `pub mod ...;` sorted alphabetically, run `cargo fmt --check`, and force-push.
