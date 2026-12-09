# Mission DSL Grammar Split

`swarm-net` maintains two separate mission DSL parsers for two different layers:

- Python (`swarm_net/mission_dsl.py`, `parse_mission_dsl`, spec #286): high-level swarm mission planning.
- Rust (`crates/swarm-core/src/mission_dsl.rs`, `parse_mission` / `validate_mission`, spec #288): low-level per-vehicle flight plan validation.

No code path passes a raw DSL script from one layer to the other.
Scripts written for one layer are intentionally rejected by the other.

## Grammar Comparison

| Aspect | Python (`swarm_net.mission_dsl`) | Rust (`swarm_core::mission_dsl`) |
| --- | --- | --- |
| Commands | `WAYPOINT x y z`, `FORMATION <name>`, `SPEED <mps>`, `HOLD <sec>`, `RTL` | `TAKEOFF <alt_m>`, `WAYPOINT x y z <speed_mps>`, `HOVER <sec>`, `LAND`, `RTL` |
| Lifecycle rules | At least one directive; no required start/end command | Must start with `TAKEOFF` and end with `LAND` or `RTL` |
| Altitude bounds | `[0.0, 500.0]` m on `WAYPOINT` | `altitude_m > 0.0` on `TAKEOFF`; no upper bound on `WAYPOINT` |
| Speed bounds | `[0.5, 50.0]` m/s on `SPEED` | `speed_mps > 0.0` on `WAYPOINT`; no upper bound |
| Hold / Hover | `HOLD <sec>` with `sec >= 0.0` | `HOVER <sec>` with `sec > 0.0` |

## Cross-Layer Examples

- A Rust script (`TAKEOFF 10` / `WAYPOINT 10 20 30 5` / `LAND`) raises `DslValidationError` in Python (`unknown command 'TAKEOFF'`).
- A Python script (`WAYPOINT 10 20 30` / `SPEED 5` / `RTL`) fails in Rust with `ParseError` (`missing speed_mps`) or `unknown command 'FORMATION'`.
