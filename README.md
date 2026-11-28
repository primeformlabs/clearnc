# ClearNC

**ClearNC** is a standalone, pure-Rust, human-readable, deterministic intermediate manufacturing language that compiles into controller-specific CNC G-code while enforcing strict compile-time safety rules and emitting full step-to-G-code traceability maps.

## Flavors (v1)

- **`lathe`** — Axisymmetric turning (explicit `dia` + `z`, CSS with mandatory `max_spindle`, `safe_index` turret retracts, chuck/tailstock keep-out checks, local turned-OD groove depth checks, OD/ID rough/finish, grooving, threading, drilling/boring, part-off). Targets **Syntec 22TA** and **Fanuc ISO turning**.
- **`mill_3axis`** — 3-Axis Cartesian milling (up to 6 cardinal setups, vise/strap-clamp/soft-jaw keep-out zones, `clamp_swap` pauses, climb-preserving `mirror_x`/`mirror_y`, `bolt_circle`, `grid`, facing, level roughing, pocketing with islands, rest-machining, profiling, slotting, hole cycles + rigid tapping, edge breaks, 3D surface finishing). Targets **Mitsubishi M80** and **Fanuc ISO milling**.
- **`mill_5axis`** — Reserved extension points (`work_plane`, `tool_axis`, `swarf`) for v2.

## Quickstart

```bash
cargo test
cargo run -- validate examples/drive_shaft_lathe.cnc
cargo run -- inspect examples/sensor_bracket_mill3.cnc
cargo run -- compile examples/drive_shaft_lathe.cnc --controller syntec_22ta
```
