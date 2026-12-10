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
